#include "Timer.h"
#include "Peripheral_isr.h"
#include "DSP2833x_Device.h"
#include "CPU_Rate.h"
#include "GPIO.h"
#include "IQMathLib.h"
#include <math.h>

void DAC_0_Write(int Value);
void DAC_1_Write(int Value);

#define PI 3.1415926535

#define SIN_METHOD_CHEBYSHEV 1
#define SIN_METHOD_CORDIC 2
#define SIN_METHOD_IQMATH 3
#ifndef SIN_METHOD
#define SIN_METHOD SIN_METHOD_IQMATH
#endif

_iq A1 = _IQ(0.5);
int epwm1_irq_cnt;
_iq SIN_Value;
int DAC_Value;
extern _iq time_delta, time;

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

#define CORDIC_ITERATIONS 14
#define CORDIC_K_IDEAL _IQ(0.60725293500888)

static _iq CORDIC_K_REAL(void)
{
	_iq K = _IQ(1.0);
	_iq poww = _IQ(1.0);
	int i;
	for (i = 0; i < CORDIC_ITERATIONS; i++)
	{
		K = _IQdiv(K, _IQsqrt(_IQ(1.0) + _IQmpy(poww, poww)));
		poww = _IQdiv(poww, _IQ(2.0));
	}
	return K;
}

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

#ifndef USE_DIRECT_DFT
#define USE_DIRECT_DFT 0
#endif
#ifndef N
#if USE_DIRECT_DFT
#define N 16
#else
#define N 256
#endif
#endif
#if N < 2 || N > 256 || (N & (N - 1))
#error N must be a power of two between 2 and 256
#endif

volatile Uint16 Cutoff_Bin = N / 8; 
volatile Uint32 Fft_Frame_Count;

typedef struct
{
    float re;
    float im;
} Complex;

static Complex block[2][N];
static Uint16 io_block, sample_index, cutoff;

#if USE_DIRECT_DFT
static Complex W[N];
static Complex spectrum[N / 2 + 1];
#else
static Complex W[N / 2];
static Uint16 bit_reverse[N];
static Uint16 stages;
#endif

void fft_init(void)
{
    Uint16 i;
    float angle;
#if !USE_DIRECT_DFT
    Uint16 bit, reverse = 0;

    stages = 0;
    for (bit = N; bit > 1; bit >>= 1)
        stages++;

for (i = 0; i < N; i++)
    {
        bit_reverse[i] = reverse;
        bit = N / 2;
        while (reverse & bit)
        {
            reverse ^= bit;
            bit >>= 1;
        }
        reverse ^= bit;
    }
#endif

    for (i = 0; i < sizeof(W) / sizeof(W[0]); i++)
    {
        angle = (2.0f * (float)PI / N) * i;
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

static void filter_bin(Complex *x, Uint16 k)
{
    if (k > cutoff && N - k > cutoff)
        x->re = x->im = 0.0f;
}

#if USE_DIRECT_DFT

static void dft_step(Complex *x, Uint16 n)
{
    Uint16 i, j, k, first;
    float re, im;

    if (n < N / 2)
    {

        for (i = n; i <= N / 2; i += N / 2)
        {
            re = im = 0.0f;
            for (j = 0; j < N; j++)
            {
                k = (i * j) % N;
                re += x[j].re * W[k].re;
                im += x[j].re * W[k].im;
            }
            spectrum[i].re = re;
            spectrum[i].im = im;
            filter_bin(&spectrum[i], i);
        }
    }
    else
    {
        first = 2 * (n - N / 2);
        for (i = first; i < first + 2; i++)
        {
            re = 0.0f;
            for (j = 1; j < N / 2; j++)
            {
                k = (i * j) % N;
                re += spectrum[j].re * W[k].re + spectrum[j].im * W[k].im;
            }

            x[i].re = spectrum[0].re + 2.0f * re
                    + ((i & 1) ? -spectrum[N / 2].re : spectrum[N / 2].re);
        }
    }
}
#else
static void butterfly(Complex *x, Uint16 number, Uint16 inverse)
{
    Uint16 stage = number / (N / 2);
    Uint16 pair = number % (N / 2);
    Uint16 half = 1U << stage;
    Uint16 j = pair & (half - 1); 
    Uint16 a = (pair - j) * 2 + j;
    Uint16 b = a + half;
    Uint16 k = j * ((N / 2) >> stage);
    float wr = W[k].re;
    float wi = inverse ? -W[k].im : W[k].im;
    float re = wr * x[b].re - wi * x[b].im;
    float im = wr * x[b].im + wi * x[b].re;

    x[b].re = x[a].re - re;
    x[b].im = x[a].im - im;
    x[a].re += re;
    x[a].im += im;
}

static void fft_transform_step(Complex *x, Uint16 n)
{

    Uint16 inverse = n >= N / 2;
    Uint16 count = stages + 2;
    Uint16 first = (n % (N / 2)) * count;
    Uint16 i, k;
    Complex temp;

    for (i = first; i < first + count; i++)
    {
        if (i < N)
        {
            k = bit_reverse[i];
            if (i < k)
            {
                temp = x[i];
                x[i] = x[k];
                x[k] = temp;
            }

            if (inverse)
                filter_bin(&x[i], k);
        }
        else
            butterfly(x, i - N, inverse);
    }
}
#endif

static _iq fft_step(_iq xn)
{
    Complex *slot = &block[io_block][sample_index];
    float output = slot->re * (1.0f / N);

    slot->re = (float)xn * (1.0f / (1UL << GLOBAL_Q));
    slot->im = 0.0f;

    if (sample_index == 0)
        cutoff = Cutoff_Bin;
#if USE_DIRECT_DFT
    dft_step(block[io_block ^ 1], sample_index);
#else
    fft_transform_step(block[io_block ^ 1], sample_index);
#endif
    if (++sample_index == N)
    {
        sample_index = 0;
        io_block ^= 1;
        Fft_Frame_Count++;
    }

    return (_iq)(output * (1UL << GLOBAL_Q));
}

void reducer(_iq *val) {
    if (*val > _IQ(0.999))
        *val = _IQ(0.999);
    if (*val < _IQ(-0.999))
        *val = _IQ(-0.999);
}

interrupt void timer0_isr(void)
{
    _iq dac_output;
    const _iq period = _IQ(2.0L * PI);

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

    dac_output = fft_step(SIN_Value);
    reducer(&dac_output);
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
