/* Calibration chirp generation + matched-filter detection.
 *
 * Auto-cal sequence (PLAN.md): unit A plays a linear sweep, unit B runs the
 * matched filter on its mic frames; the detection's per-mic TDOAs give the
 * bearing A→B (no shared clock needed). Distance is NOT derived from one-way
 * timing — see PLAN.md calibration notes (manual entry / round-trip echo).
 */
#include "adf_dsp.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define ADF_MF_MAX_N 4096
#define ADF_EPS 1e-12f

void adf_chirp_gen(float *out, int n, float f0_hz, float f1_hz, float fs_hz)
{
    const float dur = (float)n / fs_hz;
    const float k = (f1_hz - f0_hz) / dur; /* sweep rate Hz/s */
    for (int i = 0; i < n; i++) {
        const float t = (float)i / fs_hz;
        const float phase =
            2.0f * (float)M_PI * (f0_hz * t + 0.5f * k * t * t);
        /* Hann taper avoids clicks through the speaker amp. */
        const float w =
            0.5f * (1.0f - cosf(2.0f * (float)M_PI * (float)i / (float)(n - 1)));
        out[i] = 0.8f * w * sinf(phase);
    }
}

bool adf_matched_filter(const float *frame, int n, const float *tmpl, int m,
                        int *peak_offset, float *score)
{
    static float fr[ADF_MF_MAX_N], fi[ADF_MF_MAX_N];
    static float tr[ADF_MF_MAX_N], ti[ADF_MF_MAX_N];

    if (n < 8 || n > ADF_MF_MAX_N || (n & (n - 1)) != 0 || m < 1 || m > n) {
        return false;
    }

    float ef = 0.0f, et = 0.0f;
    for (int i = 0; i < n; i++) {
        fr[i] = frame[i];
        fi[i] = 0.0f;
        ef += frame[i] * frame[i];
    }
    for (int i = 0; i < n; i++) {
        tr[i] = (i < m) ? tmpl[i] : 0.0f;
        ti[i] = 0.0f;
        et += tr[i] * tr[i];
    }
    if (ef < ADF_EPS || et < ADF_EPS) {
        return false;
    }

    adf_fft(fr, fi, n, false);
    adf_fft(tr, ti, n, false);

    /* frame ⋆ template (correlation): F * conj(T) */
    for (int i = 0; i < n; i++) {
        const float gr = fr[i] * tr[i] + fi[i] * ti[i];
        const float gi = fi[i] * tr[i] - fr[i] * ti[i];
        fr[i] = gr;
        fi[i] = gi;
    }
    adf_fft(fr, fi, n, true);

    int best = 0;
    float best_v = -1e30f;
    for (int i = 0; i < n; i++) {
        if (fr[i] > best_v) {
            best_v = fr[i];
            best = i;
        }
    }

    *peak_offset = best;
    /* Normalized correlation score: 1.0 = exact template match. */
    *score = best_v / (sqrtf(ef * et) + ADF_EPS);
    if (*score > 1.0f) *score = 1.0f;
    if (*score < 0.0f) *score = 0.0f;
    return true;
}
