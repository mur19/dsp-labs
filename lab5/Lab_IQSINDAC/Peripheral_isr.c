#include "Timer.h"
#include "Peripheral_isr.h"
// #include "PWM.h"
// #include "QEP.h"
#include "DSP2833x_Device.h"
// #include "ADC.h"
// #include "CAN.h"
#include "GPIO.h"
#include "IQmathLib.h"

void DAC_0_Write(int Value);
void DAC_1_Write(int Value);

#define PI 3.14159265358979323846L

#define SIN_METHOD_CHEBYSHEV 1
#define SIN_METHOD_CORDIC 2
#define SIN_METHOD_IQMATH 3
#ifndef SIN_METHOD
#define SIN_METHOD SIN_METHOD_IQMATH
#endif

_iq A1 = _IQ(0.5L); // Амплитуда тестового синуса в Q28.
int epwm1_irq_cnt;
_iq SIN_Value;
int DAC_Value;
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

#elif SIN_METHOD == SIN_METHOD_CORDIC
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
    // _iq x = CORDIC_K_REAL();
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

#define K 2 // Два звена второго порядка.
#define VARIANT_AKULOV     1
#define VARIANT_VOYTKEVICH 5
#define VARIANT_PECHIKIN   10
#ifndef FILTER_VARIANT
#define FILTER_VARIANT VARIANT_AKULOV
#endif

// B = {b0, b1, b2}, A = {a1, a2}, a0 = 1. Частота дискретизации 100 кГц.
// Сдвиг на полшага от нуля перед _IQ() округляет коэффициент к ближайшему.
#define IQ_COEFF(value) _IQ((value) + ((value) < 0 ? -0.5L : 0.5L) / (1UL << GLOBAL_Q))

// Делитель выбран по импульсным характеристикам для |x| <= 1 в Q28.
#if FILTER_VARIANT == VARIANT_AKULOV
// ФНЧ Баттерворта 100 Гц. Частичные суммы < 0.66.
#define FILTER_SCALE_DIV 8L
static const _iq B[K][3] = {
    {IQ_COEFF(9.812611018660925e-6L), IQ_COEFF(1.962522203732185e-5L), IQ_COEFF(9.812611018660925e-6L)},
    {IQ_COEFF(9.845897911998464e-6L), IQ_COEFF(1.969179582399693e-5L), IQ_COEFF(9.845897911998464e-6L)}
};
static const _iq A[K][2] = {
    {IQ_COEFF(-1.988418017374659L), IQ_COEFF(0.9884572678187332L)},
    {IQ_COEFF(-1.995163241283863L), IQ_COEFF(0.9952026248755106L)}
};
#elif FILTER_VARIANT == VARIANT_VOYTKEVICH
// ФНЧ Чебышёва I рода 150 Гц, пульсации 0.5 дБ. Частичные суммы < 0.74.
#define FILTER_SCALE_DIV 16L
static const _iq B[K][3] = {
    {IQ_COEFF(7.6596348575881602e-6L), IQ_COEFF(1.531926971517632e-5L), IQ_COEFF(7.6596348575881602e-6L)},
    {IQ_COEFF(2.2909014333497338e-5L), IQ_COEFF(4.5818028666994675e-5L), IQ_COEFF(2.2909014333497338e-5L)}
};
static const _iq A[K][2] = {
    {IQ_COEFF(-1.992020416209636L), IQ_COEFF(0.99205194941057018L)},
    {IQ_COEFF(-1.9966058676310896L), IQ_COEFF(0.99670017950960776L)}
};
#elif FILTER_VARIANT == VARIANT_PECHIKIN
// ФВЧ Баттерворта 200 Гц. Частичные суммы < 0.93.
#define FILTER_SCALE_DIV 32L
static const _iq B[K][3] = {
    {IQ_COEFF(0.98848470198250904L), IQ_COEFF(-1.9769694039650181L), IQ_COEFF(0.98848470198250904L)},
    {IQ_COEFF(0.99517490979558232L), IQ_COEFF(-1.9903498195911646L), IQ_COEFF(0.99517490979558232L)}
};
static const _iq A[K][2] = {
    {IQ_COEFF(-1.9768913542871203L), IQ_COEFF(0.97704745364291601L)},
    {IQ_COEFF(-1.9902712416617281L), IQ_COEFF(0.99042839752060141L)}
};
#else
#error Unknown FILTER_VARIANT
#endif

static _iq X[K][2] = {{0}}; // Входные отсчёты x[n-1], x[n-2].
static _iq Y[K][2] = {{0}}; // Выходные отсчёты y[n-1], y[n-2].
_iq Filter_Output = 0;

static _iq filter_step(_iq input)
{
    _iq scaled_input = _IQmpy(input, _IQ(1.0L / FILTER_SCALE_DIV));
    _iq x, y;
    int i;

    // Обход с конца: второе звено берёт выход первого с предыдущего такта.
    for (i = K - 1; i >= 0; i--)
    {
        x = (i == 0) ? scaled_input : Y[i - 1][0];
        y = _IQmpy(B[i][0], x)
          + _IQmpy(B[i][1], X[i][0])
          + _IQmpy(B[i][2], X[i][1])
          - _IQmpy(A[i][0], Y[i][0])
          - _IQmpy(A[i][1], Y[i][1]);

        X[i][1] = X[i][0];
        X[i][0] = x;
        Y[i][1] = Y[i][0];
        Y[i][0] = y;
    }

    return Y[K - 1][0] * FILTER_SCALE_DIV;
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
    // Один вызов IQMath освобождает время для фильтра и двух передач на ЦАП.
    SIN_Value = _IQsin(time);
#endif
    SIN_Value = _IQmpy(SIN_Value, A1);
    reducer(&SIN_Value);

    Filter_Output = filter_step(SIN_Value);
    dac_output = Filter_Output;
    reducer(&dac_output);
    gpio0_set();

    // Как на стенде с sinc: канал 1 — вход, канал 0 — выход фильтра.
    DAC_Value = _IQtoQ11(SIN_Value);
    DAC_1_Write(DAC_Value);
    DAC_0_Write(_IQtoQ11(dac_output));

    // Обновляем фазу так, чтобы сумма оставалась в диапазоне Q28.
    if (time >= period - time_delta)
        time -= period - time_delta;
    else
        time += time_delta;

    CpuTimer0Regs.TCR.bit.TIF = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
