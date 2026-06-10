/* GCC-PHAT TDOA estimator + bearing math.
 *
 * Pipeline per pair: DC-remove + Hann window both frames -> FFT -> cross power
 * spectrum G = A * conj(B) -> PHAT whitening G/|G| -> IFFT -> peak search in
 * |lag| <= max_lag -> parabolic sub-sample refinement.
 *
 * Sign convention: if b[t] = a[t - D] (B hears the wavefront D samples after A)
 * the cross spectrum is e^{+jwD} and the IFFT peak lands at index (n - D),
 * i.e. signed lag -D. We return +D ("delay of B relative to A").
 */
#include "adf_dsp.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ADF_GCC_MAX_N 4096
#define ADF_EPS 1e-12f

int adf_max_lag(float mic_spacing_m, float sample_rate_hz)
{
    return (int)ceilf(mic_spacing_m / ADF_SPEED_OF_SOUND_MPS * sample_rate_hz) + 2;
}

static void window_dc(const float *x, float *re, float *im, int n)
{
    float mean = 0.0f;
    for (int i = 0; i < n; i++) {
        mean += x[i];
    }
    mean /= (float)n;
    for (int i = 0; i < n; i++) {
        const float w =
            0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)i / (float)(n - 1)));
        re[i] = (x[i] - mean) * w;
        im[i] = 0.0f;
    }
}

bool adf_gcc_phat(const float *a, const float *b, int n, float fs_hz,
                  float band_lo_hz, float band_hi_hz, int max_lag,
                  adf_gcc_result_t *out)
{
    /* Static scratch keeps this allocation-free; callers are single-threaded
     * per instance (one DSP task on target, sequential tests on host).
     * cr/ci are sized for the oversampled IFFT (see below). */
    static float ar[ADF_GCC_MAX_N / 4], ai[ADF_GCC_MAX_N / 4];
    static float br[ADF_GCC_MAX_N / 4], bi[ADF_GCC_MAX_N / 4];
    static float cr[ADF_GCC_MAX_N], ci[ADF_GCC_MAX_N];

    if (n < 8 || n > ADF_GCC_MAX_N / 4 || (n & (n - 1)) != 0 || max_lag < 1 ||
        max_lag >= n / 2) {
        return false;
    }

    /* The PHAT-whitened correlation peak is sinc-shaped, which a parabola
     * fits poorly — plain 3-point interpolation biases fractional TDOAs by
     * ~0.3 samples. Oversample the correlation by zero-padding the cross
     * spectrum before the IFFT, then refine: quantization 1/L + parabola
     * gets the error well under 0.1 sample. */
    const int L = 4;
    const int nl = n * L;

    window_dc(a, ar, ai, n);
    window_dc(b, br, bi, n);

    float ea = 0.0f, eb = 0.0f;
    for (int i = 0; i < n; i++) {
        ea += ar[i] * ar[i];
        eb += br[i] * br[i];
    }
    if (ea < ADF_EPS || eb < ADF_EPS) {
        return false;
    }

    adf_fft(ar, ai, n, false);
    adf_fft(br, bi, n, false);

    /* Whitening band in bins. Out-of-band bins are zeroed: they carry no
     * signal, and PHAT would otherwise promote their noise phase to full
     * weight (the classic band-limited-PHAT refinement). */
    int k_lo = 1, k_hi = n / 2;
    if (fs_hz > 0.0f && band_hi_hz > band_lo_hz) {
        k_lo = (int)(band_lo_hz * (float)n / fs_hz);
        k_hi = (int)(band_hi_hz * (float)n / fs_hz);
        if (k_lo < 1) k_lo = 1;
        if (k_hi > n / 2) k_hi = n / 2;
    }

    /* G = A * conj(B), PHAT-whitened, written zero-padded into (cr, ci):
     * positive freqs at [0, n/2), negative at the top of the nl array,
     * Nyquist split across both halves to keep conjugate symmetry. */
    for (int i = 0; i < nl; i++) {
        cr[i] = 0.0f;
        ci[i] = 0.0f;
    }
    for (int i = 0; i < n; i++) {
        const int k = (i <= n / 2) ? i : (n - i); /* baseband bin index */
        if (k < k_lo || k > k_hi) {
            continue;
        }
        const float gr = ar[i] * br[i] + ai[i] * bi[i];
        const float gi = ai[i] * br[i] - ar[i] * bi[i];
        const float mag = sqrtf(gr * gr + gi * gi) + ADF_EPS;
        const float wr = gr / mag;
        const float wi = gi / mag;
        if (i < n / 2) {
            cr[i] = wr;
            ci[i] = wi;
        } else if (i == n / 2) {
            cr[n / 2] = 0.5f * wr;
            ci[n / 2] = 0.5f * wi;
            cr[nl - n / 2] = 0.5f * wr;
            ci[nl - n / 2] = -0.5f * wi;
        } else {
            cr[nl - n + i] = wr;
            ci[nl - n + i] = wi;
        }
    }

    adf_fft(cr, ci, nl, true); /* cr[] = correlation, oversampled by L */

    /* Peak search over signed oversampled lags s in [-max_lag*L, max_lag*L];
     * lag s lives at index (s + nl) % nl. */
    const int max_s = max_lag * L;
    int best_s = 0;
    float best_v = -1e30f;
    float acc = 0.0f;
    for (int s = -max_s; s <= max_s; s++) {
        const float v = cr[(s + nl) % nl];
        acc += fabsf(v);
        if (v > best_v) {
            best_v = v;
            best_s = s;
        }
    }
    const float avg = acc / (float)(2 * max_s + 1);

    /* Parabolic refinement on the oversampled grid. */
    const float y0 = cr[((best_s - 1) + nl) % nl];
    const float y1 = best_v;
    const float y2 = cr[((best_s + 1) + nl) % nl];
    const float denom = y0 - 2.0f * y1 + y2;
    float delta = 0.0f;
    if (fabsf(denom) > ADF_EPS) {
        delta = 0.5f * (y0 - y2) / denom;
        if (delta > 0.5f) delta = 0.5f;
        if (delta < -0.5f) delta = -0.5f;
    }

    /* IFFT peak at -D*L  =>  D = -(best_s + delta) / L. */
    out->tdoa_samples = -((float)best_s + delta) / (float)L;
    out->peak_value = best_v;
    out->confidence =
        (best_v > ADF_EPS) ? (best_v - avg) / best_v : 0.0f;
    if (out->confidence < 0.0f) out->confidence = 0.0f;
    if (out->confidence > 1.0f) out->confidence = 1.0f;
    return true;
}

/* ------------------------------------------------------------- bearing --- */

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/* Direction cosine along a pair's baseline from that pair's TDOA.
 * tdoa = delay of the "far" mic (negative axis end) relative to the "near"
 * (positive axis end): u_axis = c * tdoa / (fs * d). */
static float dir_cos(float tdoa_samples, float spacing_m, float fs)
{
    return clampf(ADF_SPEED_OF_SOUND_MPS * tdoa_samples / (fs * spacing_m),
                  -1.0f, 1.0f);
}

void adf_bearing_2mic(float tdoa_ew_samples, float mic_spacing_m,
                      float sample_rate_hz, adf_bearing_t *out)
{
    const float ux = dir_cos(tdoa_ew_samples, mic_spacing_m, sample_rate_hz);
    const float deg = acosf(ux) * 180.0f / (float)M_PI; /* [0,180] front */
    out->bearing_deg = deg;
    out->bearing2_deg = fmodf(360.0f - deg, 360.0f);    /* rear mirror */
    out->ambiguous = true;
}

void adf_bearing_4mic(float tdoa_ew_samples, float tdoa_ns_samples,
                      float mic_spacing_m, float sample_rate_hz,
                      adf_bearing_t *out)
{
    const float ux = dir_cos(tdoa_ew_samples, mic_spacing_m, sample_rate_hz);
    const float uy = dir_cos(tdoa_ns_samples, mic_spacing_m, sample_rate_hz);
    float deg = atan2f(uy, ux) * 180.0f / (float)M_PI;
    if (deg < 0.0f) deg += 360.0f;
    out->bearing_deg = deg;
    out->bearing2_deg = -1.0f;
    out->ambiguous = false;
}

float adf_ang_diff(float a_deg, float b_deg)
{
    float d = fmodf(a_deg - b_deg + 540.0f, 360.0f) - 180.0f;
    return d;
}

float adf_rms_db(const float *x, int n)
{
    float acc = 0.0f;
    for (int i = 0; i < n; i++) {
        acc += x[i] * x[i];
    }
    const float rms = sqrtf(acc / (float)n);
    return 20.0f * log10f(rms + 1e-9f);
}
