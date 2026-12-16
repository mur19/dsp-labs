#include "DSP2833x_Device.h"
#include "IQmathLib.h"
#include "CPU_Rate.h"
#include "Main.h"
#include "PWM.h"
#include "GPIO.h"
#include "Timer.h"

void InitMcbspb_SPIMaster(void);
void DAC_0_Write(int Value);
void DAC_1_Write(int Value);
void fft_init(void);

#define PI 3.14159265

unsigned long Buffer[2];
unsigned int Null_Value;

long GlobalQ = GLOBAL_Q;
_iq time_delta, time;

void main(void)
{
	TIMER_CONFIG timer_config;

	disable_watchdog();
	disable_interrupts();
	system_control_init();

	gpio_init();

	timer_config.period_in_cpu_cycles = 9L;
	timer_config.prescale = 149;
	timer0_init(&timer_config);

InitMcbspb_SPIMaster();

	McbspbRegs.DXR1.all = 0xd002;
	while (McbspbRegs.SPCR1.bit.RRDY == 0)
	{
	}
	Null_Value = McbspbRegs.DRR1.all;

	time_delta = _IQ(2.0L * PI * 5.0L / 256.0L);
	time = _IQ(PI / 2);
	fft_init();

	EINT;

	enable_interrupts();

	forever_loop();
}

void gpio_init(void)
{
	gpio0_init(GPIO_OUT, GPIO_PIN, GPIO_ASYNC_MODE, GPIO_PULLUP_ON);

}

void forever_loop(void)
{
	while (1)
	{
	}
}

void enable_interrupts(void)
{
	EINT;
}

void disable_interrupts(void)
{
	DINT;
}

void DAC_0_Write(int Value)
{
	int DAC_Value;
	DAC_Value = (Value & 0xfff) ^ 0x800;
	McbspbRegs.DXR1.all = DAC_Value | 0x4000;
	while (McbspbRegs.SPCR1.bit.RRDY == 0)
	{
	}
	DAC_Value = McbspbRegs.DRR1.all;
}

void DAC_1_Write(int Value)
{
	int DAC_Value;
	DAC_Value = (Value & 0xfff) ^ 0x800;
	McbspbRegs.DXR1.all = DAC_Value | 0xc000;
	while (McbspbRegs.SPCR1.bit.RRDY == 0)
	{
	}
	DAC_Value = McbspbRegs.DRR1.all;
}
