#ifndef FFT_H
#define FFT_H

#include <stdint.h>

#define FFT_BITS 8
#define FFT_SIZE (1 << FFT_BITS)

#if HW_TARGET_HW40
#define FFT_ADC_MAX 2048u
#else
#define FFT_ADC_MAX 4096u
#endif

// One maximum per plot column, retaining the exact bin for peak readout.
typedef struct {
    float magnitude;
    uint16_t bin;
} fft_peak_t;

uint16_t compute_adc_spectrum(const uint8_t *first, uint16_t count, unsigned stride,
                              uint8_t window, fft_peak_t *peaks, unsigned columns);

// count: real samples at the start of input_real; the rest is zero padding.
void compute_fft(const float *input_real, uint16_t count, float *output_magnitude,
                 uint8_t window_type);
void compute_fft_bin(const float *input_real, uint16_t count, uint8_t window_type, uint16_t bin,
                     float *out_magnitude, float *out_phase_rad);

#endif // FFT_H
