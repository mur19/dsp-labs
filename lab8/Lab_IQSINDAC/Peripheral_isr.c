#include "Timer.h"
#include "Peripheral_isr.h"
#include "DSP2833x_Device.h"
#include "CPU_Rate.h"
#include "GPIO.h"
#include "IQMathLib.h"
#include <math.h>

#define PI 3.1415926535


#define SIN_METHOD_CHEBYSHEV 1
#define SIN_METHOD_CORDIC 2
#define SIN_METHOD_IQMATH 3
#ifndef SIN_METHOD
#define SIN_METHOD SIN_METHOD_IQMATH
#endif

#if SIN_METHOD != SIN_METHOD_CHEBYSHEV && SIN_METHOD != SIN_METHOD_CORDIC && SIN_METHOD != SIN_METHOD_IQMATH
#error Invalid SIN_METHOD
#endif

#ifndef N
#define N 256
#endif
#if N < 2 || N > 256 || (N & (N - 1))
#error N must be a power of two between 2 and 256
#endif

void DAC_0_Write(int Value);
void DAC_1_Write(int Value);

_iq A1 = _IQ(0.5); // Амплитуда входной синусоиды
_iq SIN_Value;
int DAC_Value;
int epwm1_irq_cnt;
extern _iq time_delta, time;

#if SIN_METHOD == SIN_METHOD_CHEBYSHEV || SIN_METHOD == SIN_METHOD_CORDIC
static _iq quadrant_reduce(_iq theta, int *sign)
{
    _iq quadrant_q = _IQdiv(theta, _IQ(PI / 2));
    long quadrant = _IQint(quadrant_q);

    switch (quadrant)
    {
    case 0:
        *sign = 1;
        return theta;
    case 1:
        *sign = 1;
        return _IQ(PI) - theta;
    case 2:
        *sign = -1;
        return theta - _IQ(PI);
    default:
        *sign = -1;
        return _IQ(2 * PI) - theta;
    }
}
#endif

#if SIN_METHOD == SIN_METHOD_CHEBYSHEV
static _iq sin_chebyshev(_iq theta)
{
    int sign;
    _iq x = _IQdiv(quadrant_reduce(theta, &sign), _IQ(PI / 2));
    _iq x2 = _IQmpy(x, x);
    _iq x3 = _IQmpy(x2, x);
    _iq x4 = _IQmpy(x2, x2);
    _iq x5 = _IQmpy(x4, x);
    _iq poly = _IQmpy(_IQ(1.57035062), x) + _IQmpy(_IQ(0.00508719), x2) - _IQmpy(_IQ(0.66666099), x3) + _IQmpy(_IQ(0.03610310), x4) + _IQmpy(_IQ(0.05512166), x5);

    return (sign > 0) ? poly : -poly;
}
#endif

#if SIN_METHOD == SIN_METHOD_CORDIC
#define CORDIC_ITERATIONS 14
#define CORDIC_K_IDEAL _IQ(0.60725293500888)

static const _iq cordic_atan_table[CORDIC_ITERATIONS] = {
    _IQ(0.785398163397448), _IQ(0.463647609000806), _IQ(0.244978663126864),
    _IQ(0.124354994546761), _IQ(0.062418809995957), _IQ(0.031239833430268),
    _IQ(0.015623728620477), _IQ(0.007812341060101), _IQ(0.003906230131967),
    _IQ(0.001953122516479), _IQ(0.000976562189559), _IQ(0.000488281211195),
    _IQ(0.000244140620149), _IQ(0.000122070311894)};

static _iq sin_cordic(_iq theta)
{
    int sign;
    _iq z = _IQ(0.0);
    _iq x = CORDIC_K_IDEAL;
    _iq y = 0;
    int i;
    _iq poww = _IQ(1.0);

    theta = quadrant_reduce(theta, &sign);

    for (i = 0; i < CORDIC_ITERATIONS; i++)
    {
        _iq d;
        _iq x_new;
        _iq y_new;

        if (z <= theta)
        {
            d = _IQ(1.0);
        }
        else
        {
            d = _IQ(-1.0);
        }

        x_new = x - _IQmpy(d, _IQmpy(y, poww));
        y_new = y + _IQmpy(d, _IQmpy(x, poww));

        x = x_new;
        y = y_new;

        z = z + _IQmpy(d, cordic_atan_table[i]);

        poww = _IQdiv(poww, _IQ(2.0));
    }

    return (sign > 0) ? y : -y;
}
#endif

// FFT: complex sample
typedef struct
{
    float re;
    float im;
} Complex;

//  один буфер принимает  отсчёты и выдаёт второй обрабатывается
static Complex block[2][N];
static Complex W[N / 2]; // Таблица поворотных множителей БПФ
static Uint16 bit_reverse[N];
static Uint16 stages;
static Uint16 io_block, sample_index, cutoff;

volatile Uint16 Filter_Enable = 0; // 0 - восстановление, 1 - ФНЧ
volatile Uint16 Cutoff_Bin = N / 8; // Граница ФНЧ
volatile Uint32 Fft_Frame_Count;
// таблицы для БПФ 0буферы
void fft_init(void)
{
    Uint16 i, length, bit, reverse = 0;
    float angle;

    // K = log2(N)
    stages = 0;
    for (length = N; length > 1; length /= 2)
        stages++;

    //поворот битов
    for (i = 0; i < N; i++)
    {
        bit_reverse[i] = reverse;
        bit = N / 2;
        while (bit != 0 && (reverse & bit))
        {
            reverse -= bit;
            bit /= 2;
        }
        reverse += bit;
    }

    
    for (i = 0; i < N / 2; i++)
    {
        angle = 2.0f * PI * i / N;
        W[i].re = cosf(angle);
        W[i].im = -sinf(angle);
    }

    for (i = 0; i < N; i++)
    {
        block[0][i].re = block[0][i].im = 0.0f;
        block[1][i].re = block[1][i].im = 0.0f;
    }

    io_block = 0;
    sample_index = 0;
    Fft_Frame_Count = 0;
}

// одна бабочка для пары 
static void butterfly(Complex *x, Uint16 number, Uint16 inverse)
{
    Uint16 stage = number / (N / 2);
    Uint16 pair = number % (N / 2);
    Uint16 half = 1U << stage;
    Uint16 length = 2 * half;
    Uint16 start = (pair / half) * length;
    Uint16 j = pair % half;
    Uint16 a = start + j;
    Uint16 b = a + half;
    Uint16 k = j * (N / length);
    Complex A = x[a];
    Complex B = x[b];
    Complex w = W[k];
    Complex T;

    if (inverse)
        w.im = -w.im;

    // T = W * B
    T.re = w.re * B.re - w.im * B.im;
    T.im = w.re * B.im + w.im * B.re;

    // A + T, A - T
    x[a].re = A.re + T.re;
    x[a].im = A.im + T.im;
    x[b].re = A.re - T.re;
    x[b].im = A.im - T.im;
}


static void filter_bin(Complex *x, Uint16 k)
{
    if (k > cutoff && k < N - cutoff)
    {
        x->re = 0.0f;
        x->im = 0.0f;
    }
}


static void permutation_step(Complex *x, Uint16 i, Uint16 inverse)
{
    Uint16 k = bit_reverse[i];
    Complex temp;

    if (i < k)
    {
        temp = x[i];
        x[i] = x[k];
        x[k] = temp;
    }

    
    if (inverse)
        filter_bin(&x[i], k);
}

// N/2 делаем   прямое , дале обратное. даем количество переастановок и бабочек
static void fft_transform_step(Complex *x, Uint16 n)
{
    Uint16 inverse = (n >= N / 2);
    Uint16 count = stages + 2; 
    Uint16 first = (n % (N / 2)) * count;
    Uint16 i;

    for (i = first; i < first + count; i++)
    {
        if (i < N)
            permutation_step(x, i, inverse);
        else
            butterfly(x, i - N, inverse);
    }
}

//когда грузим блок 1 а  когда 2
static float fft_step(float input)
{

    float output = block[io_block][sample_index].re / N;

    block[io_block][sample_index].re = input;
    block[io_block][sample_index].im = 0.0f;

    if (sample_index == 0)
    {
    if (Filter_Enable == 0)
        cutoff = N / 2;
    else
        cutoff = Cutoff_Bin;

    if (cutoff > N / 2)
        cutoff = N / 2;
    }

    fft_transform_step(block[1 - io_block], sample_index);

    sample_index++;
    if (sample_index == N)
    {
        sample_index = 0;
        io_block = 1 - io_block;
        Fft_Frame_Count++;
    }

    return output;
}

void reducer(_iq *val)
{
    if (*val > _IQ(0.999))
        *val = _IQ(0.999);
    if (*val < _IQ(-0.999))
        *val = _IQ(-0.999);
}


interrupt void timer0_isr(void)
{
    float input, output;
    _iq dac_output;
    const _iq period = _IQ(2.0 * PI);

    gpio0_clear();

#if SIN_METHOD == SIN_METHOD_CHEBYSHEV
    SIN_Value = sin_chebyshev(time);
#elif SIN_METHOD == SIN_METHOD_CORDIC
    SIN_Value = sin_cordic(time);
#else
    SIN_Value = _IQsin(time);
#endif
    SIN_Value = _IQmpy(SIN_Value, A1);
    reducer(&SIN_Value);

    input = (float)SIN_Value / (1UL << GLOBAL_Q);
    output = fft_step(input);

    
    if (output > 0.999f)
        output = 0.999f;
    if (output < -0.999f)
        output = -0.999f;
    dac_output = (_iq)(output * (1UL << GLOBAL_Q));

    gpio0_set();

    DAC_Value = _IQtoQ11(SIN_Value);
    DAC_1_Write(DAC_Value);
    DAC_0_Write(_IQtoQ11(dac_output));

    if (time >= period - time_delta)
        time -= period - time_delta;
    else
        time += time_delta;

    CpuTimer0Regs.TCR.bit.TIF = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
