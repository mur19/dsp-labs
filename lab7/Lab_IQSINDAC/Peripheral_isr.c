#include "Timer.h"
#include "Peripheral_isr.h"
#include "DSP2833x_Device.h"
#include "GPIO.h"
#include "IQmathLib.h"

void DAC_0_Write(int Value);
void DAC_1_Write(int Value);

#define TWO_PI _IQ(6.283185307179586L)
#define HILBERT_DELAY 64U
#define HILBERT_BUFFER_SIZE (2U * HILBERT_DELAY)
#define HILBERT_MASK (HILBERT_BUFFER_SIZE - 1U)

extern _iq Time_Delta, Time_Delta_2, Time, Time_2;

// 129-tap Hilbert FIR, Hamming window. Only positive odd offsets k are
// stored: h[k] = (2 / (pi*k)) * (0.54 + 0.46*cos(pi*k/64)).
static const _iq hilbert_coeff[HILBERT_DELAY / 2U] = {
	_IQ(0.636267027625L), _IQ(0.211150055466L), _IQ(0.125568714371L), _IQ(0.088500176938L),
	_IQ(0.067611500863L), _IQ(0.054086935782L), _IQ(0.044537697167L), _IQ(0.037383905333L),
	_IQ(0.031790436659L), _IQ(0.027274857719L), _IQ(0.023539387819L), _IQ(0.020390525615L),
	_IQ(0.017697248732L), _IQ(0.015367786334L), _IQ(0.013335999202L), _IQ(0.011553029188L),
	_IQ(0.009981983313L), _IQ(0.008594439352L), _IQ(0.007368084409L), _IQ(0.006285080407L),
	_IQ(0.005330908902L), _IQ(0.004493539767L), _IQ(0.003762823500L), _IQ(0.003130041084L),
	_IQ(0.002587566820L), _IQ(0.002128613549L), _IQ(0.001747038878L), _IQ(0.001437197207L),
	_IQ(0.001193826589L), _IQ(0.001011962412L), _IQ(0.000886871930L), _IQ(0.000814005183L)
};
static _iq hilbert_buffer[HILBERT_BUFFER_SIZE];
static unsigned int hilbert_write_index;

_iq AM_Value, In_Phase, Quadrature, Envelope;

void hilbert_init(void)
{
	unsigned int i;

	for (i = 0; i < HILBERT_BUFFER_SIZE; i++) {
		hilbert_buffer[i] = 0;
	}
	hilbert_write_index = 0;
}

static _iq hilbert_quadrature(unsigned int center)
{
	_iq result = 0;
	unsigned int i;

	for (i = 0; i < HILBERT_DELAY / 2U; i++) {
		unsigned int offset = 2U * i + 1U;
		_iq older = hilbert_buffer[(center - offset) & HILBERT_MASK];
		_iq newer = hilbert_buffer[(center + offset) & HILBERT_MASK];

		// h[-k] = -h[k], so each pair needs only one multiplication.
		result += _IQmpy(hilbert_coeff[i], older - newer);
	}
	return result;
}

static _iq advance_phase(_iq phase, _iq step)
{
	// Wrap before addition to keep the phase within the Q28 range.
	if (phase >= TWO_PI - step) {
		phase -= TWO_PI;
	}
	return phase + step;
}

static void reducer(_iq *val)
{
	if (*val > _IQ(0.999)) {
		*val = _IQ(0.999);
	}
	if (*val < _IQ(-0.999)) {
		*val = _IQ(-0.999);
	}
}

interrupt void timer0_isr(void)
{
	_iq dac_signal, dac_envelope;
	unsigned int center;

	gpio0_set();

	AM_Value = _IQmpy(_IQsin(Time), _IQsin(Time_2));
	hilbert_buffer[hilbert_write_index] = AM_Value;
	center = (hilbert_write_index - HILBERT_DELAY) & HILBERT_MASK;
	In_Phase = hilbert_buffer[center];
	Quadrature = hilbert_quadrature(center);
	Envelope = _IQmag(In_Phase, Quadrature); //sqrt{I^2+Q^2}
	hilbert_write_index = (hilbert_write_index + 1U) & HILBERT_MASK;

	dac_signal = AM_Value;
	dac_envelope = Envelope;
	reducer(&dac_signal);
	reducer(&dac_envelope);
	DAC_1_Write(_IQtoQ11(dac_signal));
	DAC_0_Write(_IQtoQ11(dac_envelope));

	Time = advance_phase(Time, Time_Delta);
	Time_2 = advance_phase(Time_2, Time_Delta_2);

	gpio0_clear();
	CpuTimer0Regs.TCR.bit.TIF = 1;
	PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

