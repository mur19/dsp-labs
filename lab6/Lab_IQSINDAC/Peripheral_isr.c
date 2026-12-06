#include "Timer.h"
#include "Peripheral_isr.h"
// #include "PWM.h"
// #include "QEP.h"
#include "DSP2833x_Device.h"
#include "CPU_Rate.h"
// #include "ADC.h"
// #include "CAN.h"
#include "GPIO.h"
#include "IQMathLib.h"

void DAC_0_Write(int Value);
void DAC_1_Write(int Value);

#define PI 3.1415926535

#define SIN_METHOD_CHEBYSHEV 1
#define SIN_METHOD_CORDIC 2
#define SIN_METHOD_IQMATH 3
#define SIN_METHOD SIN_METHOD_IQMATH

_iq A1 = _IQ(0.5);
int epwm1_irq_cnt;
_iq SIN_Value;
int DAC_Value;
extern _iq Time_Delta, Time;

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

#define FIR_ORDER 20
#define FIR_N (FIR_ORDER+1)
#if GLOBAL_Q != 28
#error FIR coefficients require GLOBAL_Q=28
#endif

static const _iq Fir_B[FIR_N] = {
	_IQ(0.0L), _IQ(-0.0021222718060016632080078125L), _IQ(-0.0063253529369831085205078125L),
	_IQ(-0.011611811816692352294921875L), _IQ(-0.01235465705394744873046875L), _IQ(0.0L),
	_IQ(0.031774498522281646728515625L), _IQ(0.0814359076321125030517578125L), _IQ(0.137493781745433807373046875L),
	_IQ(0.1821254901587963104248046875L), _IQ(0.1991688311100006103515625L), _IQ(0.1821254901587963104248046875L),
	_IQ(0.137493781745433807373046875L), _IQ(0.0814359076321125030517578125L), _IQ(0.031774498522281646728515625L),
	_IQ(0.0L), _IQ(-0.01235465705394744873046875L), _IQ(-0.011611811816692352294921875L),
	_IQ(-0.0063253529369831085205078125L), _IQ(-0.0021222718060016632080078125L), _IQ(0.0L)
};
static _iq Fir_X[FIR_N];
static int Fir_Position;
_iq Fir_Out;
int Fir_Ready;
int DAC_Fir_Value;

void fir_filter(_iq x)
{
	_iq y = 0;
	int k, position = Fir_Position;

	Fir_X[position] = x;
	for (k = 0; k < FIR_N; k++)
	{
		y += _IQmpy(Fir_B[k], Fir_X[position]);
		position--;
		if (position < 0)
			position = FIR_N-1;
	}
	Fir_Position++;
	if (Fir_Position == FIR_N)
		Fir_Position = 0;
	Fir_Out = y;
	Fir_Ready = 1;
}

void fir_init(void)
{
	int k;
	for (k = 0; k < FIR_N; k++)
		Fir_X[k] = 0;
	Fir_Position = 0;
	Fir_Out = 0;
	Fir_Ready = 0;
}

interrupt void timer0_isr(void)
{

	gpio0_clear();

#if SIN_METHOD == SIN_METHOD_CHEBYSHEV
	SIN_Value = sin_chebyshev(Time);
#elif SIN_METHOD == SIN_METHOD_CORDIC
	SIN_Value = sin_cordic(Time);
#elif SIN_METHOD == SIN_METHOD_IQMATH
	SIN_Value = _IQsin(Time);
#else
#error Unsupported SIN_METHOD
#endif
	SIN_Value = _IQmpy(SIN_Value, A1);
        
	if (SIN_Value > _IQ(0.999))
		SIN_Value = _IQ(0.999);
	if (SIN_Value < _IQ(-0.999))
		SIN_Value = _IQ(-0.999);

	fir_filter(SIN_Value);

	gpio0_set();

	DAC_Value = _IQtoQ11(SIN_Value);
	DAC_1_Write(DAC_Value);
	if (Fir_Ready)
	{
		DAC_Fir_Value = _IQtoQ11(Fir_Out);
		DAC_0_Write(DAC_Fir_Value);
	}

	// Time = (Time + Time_Delta) mod 2*pi. Сначала вычитаем 2*pi: Time + Time_Delta
	// может быть больше 8 (предел Q28), если Time_Delta близко к pi (f близко к FS/2)
	Time = Time - _IQ(2 * PI) + Time_Delta;
	if (Time < 0)
	{
		Time = Time + _IQ(2 * PI);
	}

	// Timer0 Interrupt Flag Clear
	CpuTimer0Regs.TCR.bit.TIF = 1;
	// PIE Group1 Acknowledgement Reset
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
