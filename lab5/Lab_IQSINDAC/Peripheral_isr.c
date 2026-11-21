#include "DSP2833x_Device.h"
#include "IQmathLib.h"
#include "CPU_Rate.h"

void DAC_0_Write(int Value);

#define K 2 // Два звена второго порядка: общий порядок 4.

// Акулов: ФНЧ Баттерворта, Fs = 100 кГц, частота среза 100 Гц.
// Для другого типа фильтра или полосы заменяются коэффициенты B и A.
// B[i] = {b0, b1, b2}, A[i] = {a1, a2}; a0 = 1.
_iq B[K][3] = {
    {_IQ(9.812611018660925e-6L), _IQ(1.962522203732185e-5L), _IQ(9.812611018660925e-6L)},
    {_IQ(9.845897911998464e-6L), _IQ(1.969179582399693e-5L), _IQ(9.845897911998464e-6L)}
};
_iq A[K][2] = {
    {_IQ(-1.988418017374659L), _IQ(0.9884572678187332L)},
    {_IQ(-1.995163241283863L), _IQ(0.9952026248755106L)}
};

_iq X[K][2];       // X[i][0] = x(n-1), X[i][1] = x(n-2).
_iq Y[K][2];       // Y[i][0] = y(n-1), Y[i][1] = y(n-2).
_iq Stage_Out[K];  // Выход каждого звена.
_iq Filter_Input, Filter_Output;
unsigned long Filter_Fs;

int filter_init(unsigned long timer_period, unsigned int timer_prescale)
{
    int i;

    Filter_Fs = CPU_FREQ / (timer_prescale + 1L) / (timer_period + 1L);
    for (i = 0; i < K; i++) {
        X[i][0] = X[i][1] = 0;
        Y[i][0] = Y[i][1] = 0;
        Stage_Out[i] = 0;
    }
    Filter_Input = Filter_Output = 0;
    return Filter_Fs == 100000L; // Эти коэффициенты рассчитаны для 100 кГц.
}

_iq filter_step(_iq input)
{
    _iq x, y;
    int i;

    // Звенья с конца, как в lab4: второе берёт старый выход первого.
    // Между звеньями получается задержка на один отсчёт.
    for (i = K - 1; i >= 0; i--) {
        x = (i == 0) ? input : Stage_Out[i - 1];

        // y(n) = b0*x(n) + b1*x(n-1) + b2*x(n-2)
        //                    - a1*y(n-1) - a2*y(n-2).
        y = _IQmpy(B[i][0], x)
          + _IQmpy(B[i][1], X[i][0])
          + _IQmpy(B[i][2], X[i][1])
          - _IQmpy(A[i][0], Y[i][0])
          - _IQmpy(A[i][1], Y[i][1]);

        // Сначала используем старые отсчёты, затем сдвигаем их с конца.
        X[i][1] = X[i][0];
        X[i][0] = x;
        Y[i][1] = Y[i][0];
        Y[i][0] = y;
        Stage_Out[i] = y;
    }
    return Stage_Out[K - 1];
}

interrupt void timer0_isr(void)
{
    AdcRegs.ADCTRL2.bit.SOC_SEQ1 = 1;
    CpuTimer0Regs.TCR.bit.TIF = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}

interrupt void adc_isr(void)
{
    long adc_code = AdcRegs.ADCRESULT0 >> 4;
    long dac_code;

    // АЦП 0..4095 -> IQ [-0.5; 0.5).
    Filter_Input = (adc_code - 2048L) * (_IQ(1.0L) / 4096L);
    Filter_Output = filter_step(Filter_Input);

    // Обратный масштаб: знаковый код -2048..2047 для DAC_0_Write().
    dac_code = _IQtoIQ12(Filter_Output);
    if (dac_code > 2047L) dac_code = 2047L;
    if (dac_code < -2048L) dac_code = -2048L;
    DAC_0_Write((int)dac_code);

    AdcRegs.ADCTRL2.bit.RST_SEQ1 = 1;
    AdcRegs.ADCST.bit.INT_SEQ1_CLR = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP1;
}
