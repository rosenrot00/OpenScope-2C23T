#include "fft.h"

typedef struct {
    float real;
    float imag;
} complex_t;

typedef struct { int16_t real, imag; } packed_pair_t;

// Bode's complex phase measurement and the scope spectrum never run concurrently.
static union {
    complex_t bode[FFT_SIZE];
    packed_pair_t adc[FFT_ADC_MAX / 2u];
} work;

#define FFT_PI_RAD 3.14159265f
#define FFT_TWO_PI_RAD 6.2831853f
#define FFT_HALF_PI_RAD 1.57079632f

// Taylor series trig approx. The firmware links without libm, so sinf is not available.
static float local_sin(float x) {
    // Normalize angle to (-PI, PI]
    while (x > FFT_PI_RAD)  x -= FFT_TWO_PI_RAD;
    while (x <= -FFT_PI_RAD) x += FFT_TWO_PI_RAD;

    // Fold into [-PI/2, PI/2] with sin(PI - x) = sin(x): the series is only accurate near zero,
    // and near +-PI the error was large enough to put a phantom line into every FFT.
    if (x > FFT_HALF_PI_RAD) x = FFT_PI_RAD - x;
    if (x < -FFT_HALF_PI_RAD) x = -FFT_PI_RAD - x;

    // sin(x) = x - x^3/3! + x^5/5! - x^7/7! + x^9/9! - x^11/11!, error below 1e-7 at PI/2
    float x2 = x * x;
    float term = x;
    float sum = x;

    term = (term * x2) / 6.0f;    // x^3 / 3!
    sum -= term;
    term = (term * x2) / 20.0f;   // x^5 / 5!
    sum += term;
    term = (term * x2) / 42.0f;   // x^7 / 7!
    sum -= term;
    term = (term * x2) / 72.0f;   // x^9 / 9!
    sum += term;
    term = (term * x2) / 110.0f;  // x^11 / 11!
    sum -= term;

    return sum;
}

static float local_cos(float x) {
    // cos(x) = sin(x + PI/2)
    return local_sin(x + FFT_HALF_PI_RAD);
}

static float local_atan2(float y, float x) {
    if (x == 0.0f) {
        return y > 0.0f ? 1.57079632f : -1.57079632f;
    }

    float ax = x < 0.0f ? -x : x;
    float ay = y < 0.0f ? -y : y;
    float a = (ax < ay) ? ax / ay : ay / ax;
    float s = a * a;
    float r = (((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a);
    if (ay > ax) {
        r = 1.57079632f - r;
    }
    if (x < 0.0f) {
        r = 3.14159265f - r;
    }
    if (y < 0.0f) {
        r = -r;
    }
    return r;
}

static float local_sqrt(float x) {
    if (x <= 0.0f) return 0.0f;
    union { float value; uint32_t bits; } seed = { .value = x };
    float scale = 1.0f;

    if (seed.bits >= 0x7F800000u) return x;
    if (seed.bits < 0x00800000u) {
        x *= 16777216.0f;
        seed.value = x;
        scale = 0.000244140625f;
    }
    // Estimate from the exponent so four iterations also converge for large FFT bins.
    seed.bits = (seed.bits >> 1) + 0x1FC00000u;
    float guess = seed.value;
    for (int i = 0; i < 4; i++) {
        guess = 0.5f * (guess + x / guess);
    }
    return guess * scale;
}

// bit-reversal
static uint8_t fft_bit_reverse(uint8_t index) {
    uint8_t rev = 0;
    for (uint8_t i = 0; i < FFT_BITS; i++) {
        if (index & (1 << i)) {
            rev |= (1u << (FFT_BITS - 1u - i));
        }
    }
    return rev;
}

// Sum of the symmetric window over count points.
static float fft_window_gain(uint8_t window_type, uint16_t count) {
    if (window_type == 0) {
        return 0.5f * (float)(count - 1u);
    }
    if (window_type == 1) {
        return 0.54f * (float)count - 0.46f;
    }
    if (window_type == 2) {
        return 0.42f * (float)count - 0.42f;
    }
    return (float)count;
}

// Re-seed the phase periodically to bound drift. One rotation per twiddle,
// not per butterfly, and no table in flash.
static complex_t fft_phase(float angle) {
    return (complex_t){local_cos(angle), local_sin(angle)};
}

static complex_t fft_rotate(complex_t v, complex_t step) {
    return (complex_t){v.real * step.real - v.imag * step.imag,
                       v.imag * step.real + v.real * step.imag};
}

static int32_t fft_round(float x) {
    return (int32_t)(x < 0 ? x - 0.5f : x + 0.5f);
}

static float fft_window_weight(uint8_t window, float c) {
    if (window == 0) return 0.5f - 0.5f * c;
    if (window == 1) return 0.54f - 0.46f * c;
    if (window == 2) return 0.34f - 0.5f * c + 0.16f * c * c;
    return 1.0f;
}

// Pack even and odd real samples into a half-length complex transform.
// A peak input of 2^14 leaves room for sqrt(2) in each complex pair.
// Dividing each butterfly by two bounds every stage, even at full scale.
static void fft_packed_transform(unsigned pairs) {
    for (unsigned half = 1; half < pairs; half <<= 1) {
        float angle = -FFT_PI_RAD / half;
        complex_t step = fft_phase(angle), w = {1, 0};
        for (unsigned j = 0; j < half; ++j) {
            if (j && !(j & 63u)) w = fft_phase(j * angle);
            // Q15 coefficients in 32-bit registers can represent +1 exactly.
            // The final shift combines rounding, Q15 conversion and /2.
            const int32_t c = fft_round(w.real * 32768.0f);
            const int32_t s = fft_round(w.imag * 32768.0f);
            for (unsigned i = j; i < pairs; i += 2u * half) {
                packed_pair_t a = work.adc[i], b = work.adc[i + half];
                int32_t r = c * b.real - s * b.imag;
                int32_t im = c * b.imag + s * b.real;
                int32_t ar = (a.real + 1) * 32768, ai = (a.imag + 1) * 32768;
                work.adc[i] = (packed_pair_t){(ar + r) >> 16, (ai + im) >> 16};
                work.adc[i + half] = (packed_pair_t){(ar - r) >> 16, (ai - im) >> 16};
            }
            w = fft_rotate(w, step);
        }
    }
}

uint16_t compute_adc_spectrum(const uint8_t *first, uint16_t count, unsigned stride,
                              uint8_t window, fft_peak_t *peaks, unsigned columns) {
    if (!first || !stride || !peaks || !columns || count < 2u || count > FFT_ADC_MAX) return 0;
    unsigned n = FFT_SIZE;
    while (n < count) n <<= 1;
    unsigned pairs = n / 2u;
    unsigned sum = 0, lo = 255, hi = 0;
    for (unsigned x = 0; x < columns; ++x) peaks[x] = (fft_peak_t){0};
    for (unsigned i = 0; i < count; ++i) {
        unsigned code = first[i * stride];
        sum += code;
        if (code < lo) lo = code;
        if (code > hi) hi = code;
    }
    if (lo == hi) return n;
    float mean = (float)sum / count;
    float extent = mean - lo > hi - mean ? mean - lo : hi - mean;
    float scale = 16384.0f / extent;
    if (count < 4u) window = 3u;
    float angle = FFT_TWO_PI_RAD / (count - 1u);
    complex_t step = fft_phase(angle), w = {1, 0};
    // Direct bit-reversed load, no copy, resampling, or windowing of padding.
    for (unsigned i = 0, rev = 0; i < n; i += 2) {
        int16_t a = 0, b = 0;
        if (i < count) {
            if (i && !(i & 63u)) w = fft_phase(i * angle);
            a = fft_round((first[i * stride] - mean) * scale * fft_window_weight(window, w.real));
            w = fft_rotate(w, step);
            if (i + 1u < count)
                b = fft_round((first[(i + 1u) * stride] - mean) * scale * fft_window_weight(window, w.real));
            w = fft_rotate(w, step);
        }
        work.adc[rev] = (packed_pair_t){a, b};
        unsigned bit = pairs / 2u;
        while (rev & bit) { rev ^= bit; bit >>= 1; }
        rev |= bit;
    }
    fft_packed_transform(pairs);

    // Recover X[k] from Z[k] and conj(Z[M-k]) and reduce power before sqrt.
    angle = -FFT_PI_RAD / pairs;
    step = w = fft_phase(angle);
    for (unsigned k = 1; k < pairs; ++k) {
        if (!(k & 63u)) w = fft_phase(k * angle);
        packed_pair_t a = work.adc[k], b = work.adc[pairs - k];
        complex_t d = fft_rotate((complex_t){a.real - b.real, a.imag + b.imag}, w);
        float r = a.real + b.real + d.imag;
        float im = a.imag - b.imag - d.real;
        float power = r * r + im * im;
        fft_peak_t *p = &peaks[k * columns / pairs];
        if (power > p->magnitude) *p = (fft_peak_t){power, k};
        w = fft_rotate(w, step);
    }
    float gain = pairs / (scale * fft_window_gain(window, count));
    for (unsigned x = 0; x < columns; ++x)
        peaks[x].magnitude = local_sqrt(peaks[x].magnitude) * gain;
    return n;
}

static void fft_compute_complex(const float *input_real, uint16_t count, uint8_t window_type,
                                complex_t *data) {
    if (count > FFT_SIZE) count = FFT_SIZE;
    if (count < 4u) window_type = 3u;
    // Window only the real samples and keep amplitudes comparable to a full record.
    float scale = count ? fft_window_gain(window_type, FFT_SIZE) / fft_window_gain(window_type, count) : 0;
    float angle_step = count > 1u ? FFT_TWO_PI_RAD / (count - 1u) : 0;

    for (int i = 0; i < FFT_SIZE; i++) {
        uint8_t rev_idx = fft_bit_reverse((uint8_t)i);
        float sample = 0.0f;
        if (i < count) {
            float w = window_type < 3u ? fft_window_weight(window_type, local_cos(i * angle_step)) : 1.0f;
            sample = input_real[i] * (w * scale);
        }
        data[rev_idx] = (complex_t){sample, 0.0f};
    }

    for (int size = 2; size <= FFT_SIZE; size <<= 1) {
        int half_size = size >> 1;
        float tab_step = -2.0f * 3.14159265f / (float)size;

        for (int i = 0; i < FFT_SIZE; i += size) {
            for (int j = 0; j < half_size; j++) {
                float angle = (float)j * tab_step;
                float twiddle_real = local_cos(angle);
                float twiddle_imag = local_sin(angle);

                int t_idx = i + j + half_size;
                int u_idx = i + j;

                float t_real = data[t_idx].real * twiddle_real - data[t_idx].imag * twiddle_imag;
                float t_imag = data[t_idx].real * twiddle_imag + data[t_idx].imag * twiddle_real;

                data[t_idx].real = data[u_idx].real - t_real;
                data[t_idx].imag = data[u_idx].imag - t_imag;
                data[u_idx].real += t_real;
                data[u_idx].imag += t_imag;
            }
        }
    }
}

void compute_fft(const float *input_real, uint16_t count, float *output_magnitude,
                 uint8_t window_type) {
    fft_compute_complex(input_real, count, window_type, work.bode);

    for (int i = 0; i < FFT_SIZE / 2; i++) {
        float r = work.bode[i].real;
        float im = work.bode[i].imag;
        output_magnitude[i] = local_sqrt(r * r + im * im);
    }
}

void compute_fft_bin(const float *input_real, uint16_t count, uint8_t window_type, uint16_t bin,
                     float *out_magnitude, float *out_phase_rad) {
    uint16_t idx;

    if (out_magnitude) {
        *out_magnitude = 0.0f;
    }
    if (out_phase_rad) {
        *out_phase_rad = 0.0f;
    }
    if (!out_magnitude && !out_phase_rad) {
        return;
    }

    fft_compute_complex(input_real, count, window_type, work.bode);

    idx = bin;
    if (idx >= (uint16_t)(FFT_SIZE / 2)) {
        idx = (uint16_t)((FFT_SIZE / 2) - 1u);
    }
    if (idx < 1u) {
        idx = 1u;
    }

    {
        float r = work.bode[idx].real;
        float im = work.bode[idx].imag;
        if (out_magnitude) {
            *out_magnitude = local_sqrt(r * r + im * im);
        }
        if (out_phase_rad) {
            *out_phase_rad = local_atan2(im, r);
        }
    }
}

// Manually satisfy the bare-metal __aeabi_memclr4 symbol requirement
__attribute__((used)) 
void __aeabi_memclr4(void *dest, unsigned int bytes) {
    uint32_t *d = (uint32_t *)dest;
    unsigned int words = bytes >> 2; // Divide by 4 to get word count
    
    while (words--) {
        *d++ = 0;
    }
}
