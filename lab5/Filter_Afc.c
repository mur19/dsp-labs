/*
 * Автономная программа C99 для запуска на компьютере.
 * gcc Filter_Afc.c -std=c99 -O2 -lm -o Filter_Afc.exe
 *
 * H(z) = (b[0] + b[1]*z^-1 + ... + b[4]*z^-4) /
 *        (a[0] + a[1]*z^-1 + ... + a[4]*z^-4).
 *
 * Все пользовательские настройки находятся ниже.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#define ORDER 4
#ifndef Q_BITS
#define Q_BITS 28  /* Число ДРОБНЫХ разрядов в знаковом 32-битном слове. */
#endif
#define GLOBAL_Q Q_BITS
#include "Lab_IQSINDAC/IQmathLib.h"

#define INTERVALS 100000  /* Число интервалов частотной сетки. */

static const double FS_HZ = 100000.0;
static const double F_MIN_HZ = 1.0;
static const double F_MAX_HZ = 100.0;
static const double ERROR_LIMIT = 0.0001; /* Абсолютный допуск: 0.01% от 1. */

/* Акулов: ФНЧ Баттерворта, порядок 4, Fs = 100 кГц, срез = 100 Гц.
 * Билинейное преобразование с предыскажением частоты среза; a[0] = 1.
 * При текущем Q_BITS = 16 все bq[] равны нулю из-за малости b[].
 */
static const double b[ORDER + 1] = {
    9.6613966339886709e-11,
    3.8645586535954684e-10,
    5.7968379803932023e-10,
    3.8645586535954684e-10,
    9.6613966339886709e-11
};
static const double a[ORDER + 1] = {
    1.0,
    -3.9835812586585213,
    5.9508784292666999,
    -3.9510124365728339,
    0.983715267510479
};

/* Преобразование коэффициента настоящим макросом _IQ() из IQmathLib. */
static int quantize(double value, double scale, double *quantized)
{
    double scaled = value * scale;
    _iq code;

    if (!isfinite(scaled) || scaled < INT32_MIN || scaled > INT32_MAX)
        return 0;
    code = _IQ(value);
    *quantized = (double)code / scale;
    return 1;
}

/* A(f) = |H(exp(j*2*pi*f/Fs))|. Обе АЧХ считаются в double. */
static double amplitude(const double numerator[], const double denominator[],
                        double frequency)
{
    const double pi = 3.14159265358979323846;
    double w = 2.0 * pi * frequency / FS_HZ;
    double nr = 0.0, ni = 0.0, dr = 0.0, di = 0.0;
    int k;

    for (k = 0; k <= ORDER; ++k) {
        double c = cos(k * w);
        double s = sin(k * w);
        nr += numerator[k] * c;
        ni -= numerator[k] * s;
        dr += denominator[k] * c;
        di -= denominator[k] * s;
    }
    return hypot(nr, ni) / hypot(dr, di);
}

int main(void)
{
    double bq[ORDER + 1], aq[ORDER + 1];
    double scale = ldexp(1.0, Q_BITS);
    double max_error = -1.0, max_frequency = F_MIN_HZ;
    double ideal_at_max = 0.0, quantized_at_max = 0.0;
    long j;
    int k;

    if (Q_BITS < 1 || Q_BITS > 30 || INTERVALS < 1 ||
        !isfinite(FS_HZ) || FS_HZ <= 0.0 ||
        !isfinite(F_MIN_HZ) || !isfinite(F_MAX_HZ) ||
        F_MIN_HZ < 0.0 || F_MAX_HZ < F_MIN_HZ || F_MAX_HZ > FS_HZ / 2.0 ||
        !isfinite(ERROR_LIMIT) || ERROR_LIMIT < 0.0) {
        fprintf(stderr, "Invalid settings.\n");
        return 1;
    }

    for (k = 0; k <= ORDER; ++k) {
        if (!quantize(b[k], scale, &bq[k]) || !quantize(a[k], scale, &aq[k])) {
            fprintf(stderr, "Coefficient %d does not fit signed 32-bit Q%d.\n",
                    k, Q_BITS);
            return 1;
        }
    }
    if (a[0] == 0.0 || aq[0] == 0.0) {
        fprintf(stderr, "a[0] must be nonzero before and after quantization.\n");
        return 1;
    }

    /* Максимум ПО СЕТКЕ, включая обе границы указанной полосы. */
    for (j = 0; j <= INTERVALS; ++j) {
        double f = F_MIN_HZ + (F_MAX_HZ - F_MIN_HZ) * j / INTERVALS;
        double ideal = amplitude(b, a, f);
        double quantized = amplitude(bq, aq, f);
        double difference = fabs(ideal - quantized);

        if (!isfinite(ideal) || !isfinite(quantized)) {
            fprintf(stderr, "Undefined frequency response at %.12g Hz.\n", f);
            return 1;
        }
        if (difference > max_error) {
            max_error = difference;
            max_frequency = f;
            ideal_at_max = ideal;
            quantized_at_max = quantized;
        }
    }

    printf("Fractional bits:       %d\n", Q_BITS);
    printf("Frequency step (Hz):   %.12g\n", (F_MAX_HZ - F_MIN_HZ) / INTERVALS);
    printf("Max |Aq - Aideal|:     %.12g\n", max_error);
    printf("Frequency (Hz):        %.12g\n", max_frequency);
    printf("Ideal amplitude:       %.12g\n", ideal_at_max);
    printf("Quantized amplitude:   %.12g\n", quantized_at_max);
    printf("Error limit:           %.12g\n", ERROR_LIMIT);
    printf("Result:                %s\n", max_error <= ERROR_LIMIT ? "PASS" : "FAIL");
    return 0;
}
