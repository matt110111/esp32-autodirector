/* Host-side unit tests for the dsp_core kernel (no hardware needed).
 * Build: make -C tests/host && ./tests/host/test_dsp
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adf_dsp.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define N 1024
#define FS 16000.0f

static int g_failures;

#define CHECK(cond, ...)                                                   \
    do {                                                                   \
        if (!(cond)) {                                                     \
            g_failures++;                                                  \
            printf("FAIL %s:%d  ", __func__, __LINE__);                    \
            printf(__VA_ARGS__);                                           \
            printf("\n");                                                  \
        }                                                                  \
    } while (0)

static unsigned s_rng = 12345;
static float frand(void) /* deterministic uniform [-1,1) */
{
    s_rng = s_rng * 1103515245u + 12345u;
    return ((float)((s_rng >> 16) & 0x7fff) / 16384.0f) - 1.0f;
}

/* Broadband test signals with EXACT fractional delays, built in the
 * frequency domain: one random band-limited spectrum (200-3500 Hz, speech-
 * like), each output channel gets e^{-jw*delay} applied. Narrowband tones
 * are a known-degenerate input for GCC-PHAT (staircase phase), so broadband
 * is both the realistic and the correct test stimulus. */
static void gen_delayed_set(float *outs[], const float *delays, int nch,
                            int n)
{
    static float mag[N], ph[N];
    static float re[N], im[N];

    const int k_lo = (int)(200.0f * (float)n / FS);
    const int k_hi = (int)(3500.0f * (float)n / FS);

    s_rng = 777; /* same spectrum for every channel */
    for (int k = 0; k <= n / 2; k++) {
        const bool in_band = (k >= k_lo && k <= k_hi);
        mag[k] = in_band ? (0.5f + 0.5f * fabsf(frand())) : 0.0f;
        ph[k] = (float)M_PI * frand();
    }

    for (int c = 0; c < nch; c++) {
        const float d = delays[c];
        memset(re, 0, sizeof(re));
        memset(im, 0, sizeof(im));
        for (int k = 1; k < n / 2; k++) {
            const float phase =
                ph[k] - 2.0f * (float)M_PI * (float)k * d / (float)n;
            const float vr = mag[k] * cosf(phase);
            const float vi = mag[k] * sinf(phase);
            re[k] = vr;
            im[k] = vi;
            re[n - k] = vr;   /* conjugate symmetry -> real signal */
            im[n - k] = -vi;
        }
        adf_fft(re, im, n, true);
        for (int i = 0; i < n; i++) {
            outs[c][i] = re[i];
        }
    }
}

/* Two-channel convenience wrapper: b lags a by delay_samples. */
static void gen_pair(float *a, float *b, int n, float delay_samples)
{
    float *outs[2] = {a, b};
    const float delays[2] = {0.0f, delay_samples};
    gen_delayed_set(outs, delays, 2, n);
}

static void test_fft_roundtrip(void)
{
    float re[N], im[N], re0[N];
    for (int i = 0; i < N; i++) {
        re[i] = re0[i] = frand();
        im[i] = 0.0f;
    }
    adf_fft(re, im, N, false);
    adf_fft(re, im, N, true);
    float maxerr = 0.0f;
    for (int i = 0; i < N; i++) {
        const float e = fabsf(re[i] - re0[i]);
        if (e > maxerr) maxerr = e;
    }
    CHECK(maxerr < 1e-3f, "roundtrip err %g", (double)maxerr);
}

static void test_gcc_phat_integer_delay(void)
{
    float a[N], b[N];
    adf_gcc_result_t r;
    for (int d = -6; d <= 6; d += 3) {
        gen_pair(a, b, N, (float)d); /* b lags a by d samples */
        CHECK(adf_gcc_phat(a, b, N, FS, 200.0f, 3500.0f, 16, &r), "gcc failed d=%d", d);
        CHECK(fabsf(r.tdoa_samples - (float)d) < 0.1f,
              "d=%d est=%.3f", d, (double)r.tdoa_samples);
    }
}

static void test_gcc_phat_fractional_delay(void)
{
    float a[N], b[N];
    adf_gcc_result_t r;
    const float delays[] = {-3.5f, -1.25f, 0.5f, 2.75f};
    for (size_t i = 0; i < sizeof(delays) / sizeof(delays[0]); i++) {
        gen_pair(a, b, N, delays[i]);
        CHECK(adf_gcc_phat(a, b, N, FS, 200.0f, 3500.0f, 16, &r), "gcc failed");
        CHECK(fabsf(r.tdoa_samples - delays[i]) < 0.1f,
              "want %.2f est=%.3f", (double)delays[i],
              (double)r.tdoa_samples);
    }
}

static void test_gcc_confidence(void)
{
    float a[N], b[N];
    adf_gcc_result_t coherent, incoherent;

    gen_pair(a, b, N, 2.0f);
    CHECK(adf_gcc_phat(a, b, N, FS, 200.0f, 3500.0f, 16, &coherent), "gcc failed");

    for (int i = 0; i < N; i++) {
        a[i] = frand();
        b[i] = frand(); /* unrelated noise */
    }
    CHECK(adf_gcc_phat(a, b, N, FS, 200.0f, 3500.0f, 16, &incoherent), "gcc failed");
    CHECK(coherent.confidence > incoherent.confidence,
          "coherent %.2f <= incoherent %.2f", (double)coherent.confidence,
          (double)incoherent.confidence);
}

/* End-to-end synthetic bearing: place a source at azimuth phi, derive each
 * mic's arrival delay from geometry, run the full TDOA->bearing path. */
static void synth_bearing(float phi_deg, float spacing_m, float *tdoa_ew,
                          float *tdoa_ns)
{
    const float phi = phi_deg * (float)M_PI / 180.0f;
    const float ux = cosf(phi), uy = sinf(phi);
    /* arrival time at mic p (relative): t_p = -(p . u)/c  */
    const float h = spacing_m / 2.0f;
    const float tE = -(+h * ux) / ADF_SPEED_OF_SOUND_MPS * FS;
    const float tW = -(-h * ux) / ADF_SPEED_OF_SOUND_MPS * FS;
    const float tN = -(+h * uy) / ADF_SPEED_OF_SOUND_MPS * FS;
    const float tS = -(-h * uy) / ADF_SPEED_OF_SOUND_MPS * FS;
    *tdoa_ew = tW - tE; /* delay of W relative to E */
    *tdoa_ns = tS - tN;
}

static void test_bearing_4mic_from_signals(void)
{
    const float spacing = 0.06f;
    const float angles[] = {0.0f, 37.0f, 90.0f, 145.0f, 222.0f, 311.0f};
    float e[N], w[N], n_[N], s[N];

    for (size_t i = 0; i < sizeof(angles) / sizeof(angles[0]); i++) {
        float dew, dns;
        synth_bearing(angles[i], spacing, &dew, &dns);

        /* absolute per-mic delays from one source spectrum */
        float *outs[4] = {e, w, n_, s};
        const float delays[4] = {0.0f, dew, 0.0f, dns};
        gen_delayed_set(outs, delays, 4, N);

        adf_gcc_result_t rew, rns;
        CHECK(adf_gcc_phat(e, w, N, FS, 200.0f, 3500.0f, 8, &rew), "gcc ew");
        CHECK(adf_gcc_phat(n_, s, N, FS, 200.0f, 3500.0f, 8, &rns), "gcc ns");

        adf_bearing_t b;
        adf_bearing_4mic(rew.tdoa_samples, rns.tdoa_samples, spacing, FS, &b);
        const float err = fabsf(adf_ang_diff(b.bearing_deg, angles[i]));
        CHECK(err < 4.0f, "phi=%g got %.1f (err %.1f)", (double)angles[i],
              (double)b.bearing_deg, (double)err);
        CHECK(!b.ambiguous, "4mic must be unambiguous");
    }
}

static void test_bearing_2mic_mirror(void)
{
    const float spacing = 0.06f;
    float dew, dns;
    synth_bearing(60.0f, spacing, &dew, &dns);

    adf_bearing_t b;
    adf_bearing_2mic(dew, spacing, FS, &b);
    CHECK(fabsf(b.bearing_deg - 60.0f) < 3.0f, "got %.1f",
          (double)b.bearing_deg);
    CHECK(fabsf(adf_ang_diff(b.bearing2_deg, -60.0f)) < 3.0f,
          "mirror got %.1f", (double)b.bearing2_deg);
    CHECK(b.ambiguous, "2mic must flag ambiguity");
}

static void test_vad(void)
{
    adf_vad_t v;
    adf_vad_init(&v, 9.0f, 2);
    float quiet[N], loud[N];
    for (int i = 0; i < N; i++) {
        quiet[i] = 0.001f * frand();
        loud[i] = 0.5f * sinf(2.0f * (float)M_PI * 440.0f * (float)i / FS);
    }
    /* settle the floor on silence */
    bool any_speech = false;
    for (int k = 0; k < 50; k++) {
        any_speech |= adf_vad_update(&v, quiet, N);
    }
    CHECK(!any_speech, "silence flagged as speech");
    CHECK(adf_vad_update(&v, loud, N), "speech missed");
    /* hangover then release */
    adf_vad_update(&v, quiet, N);
    adf_vad_update(&v, quiet, N);
    CHECK(!adf_vad_update(&v, quiet, N), "hangover never released");
}

static void test_tracker(void)
{
    adf_tracker_t t;
    adf_tracker_init(&t, 0.4f, 8.0f, 5);

    /* converge near 90 with noisy input */
    float rep = 0.0f;
    for (int k = 0; k < 40; k++) {
        rep = adf_tracker_update(&t, 90.0f + 3.0f * frand(), 0.9f);
    }
    CHECK(fabsf(adf_ang_diff(rep, 90.0f)) < 5.0f, "rep %.1f", (double)rep);

    /* small jitter inside dead-band must not move the report */
    const float held = t.reported_deg;
    adf_tracker_update(&t, held + 4.0f, 0.9f);
    CHECK(t.reported_deg == held, "dead-band leaked");

    /* a real move must escape it */
    for (int k = 0; k < 40; k++) {
        adf_tracker_update(&t, 150.0f, 0.9f);
    }
    CHECK(fabsf(adf_ang_diff(t.reported_deg, 150.0f)) < 8.0f,
          "no escape: %.1f", (double)t.reported_deg);

    /* wrap-around averaging: 350 and 10 should settle near 0, not 180 */
    adf_tracker_init(&t, 0.4f, 8.0f, 5);
    for (int k = 0; k < 40; k++) {
        adf_tracker_update(&t, (k % 2) ? 350.0f : 10.0f, 0.9f);
    }
    CHECK(fabsf(adf_ang_diff(t.reported_deg, 0.0f)) < 12.0f,
          "wrap avg %.1f", (double)t.reported_deg);

    /* silence hold then invalidate */
    for (int k = 0; k < 5; k++) {
        adf_tracker_idle(&t);
        CHECK(t.valid, "dropped during hold");
    }
    adf_tracker_idle(&t);
    CHECK(!t.valid, "hold never expired");
}

static void test_chirp_matched_filter(void)
{
    enum { M = 512, FRAME = 2048, OFFSET = 700 };
    static float tmpl[M], frame[FRAME];
    adf_chirp_gen(tmpl, M, 800.0f, 4000.0f, FS);

    for (int i = 0; i < FRAME; i++) {
        frame[i] = 0.02f * frand(); /* noise floor */
    }
    for (int i = 0; i < M; i++) {
        frame[OFFSET + i] += 0.7f * tmpl[i];
    }

    int off = -1;
    float score = 0.0f;
    CHECK(adf_matched_filter(frame, FRAME, tmpl, M, &off, &score), "mf fail");
    CHECK(abs(off - OFFSET) <= 1, "offset %d want %d", off, OFFSET);
    CHECK(score > 0.5f, "weak score %.2f", (double)score);

    /* no chirp present -> low score */
    for (int i = 0; i < FRAME; i++) {
        frame[i] = 0.5f * frand();
    }
    CHECK(adf_matched_filter(frame, FRAME, tmpl, M, &off, &score), "mf fail");
    CHECK(score < 0.3f, "false-positive score %.2f", (double)score);
}

int main(void)
{
    test_fft_roundtrip();
    test_gcc_phat_integer_delay();
    test_gcc_phat_fractional_delay();
    test_gcc_confidence();
    test_bearing_4mic_from_signals();
    test_bearing_2mic_mirror();
    test_vad();
    test_tracker();
    test_chirp_matched_filter();

    if (g_failures) {
        printf("%d FAILURE(S)\n", g_failures);
        return 1;
    }
    printf("all dsp_core tests passed\n");
    return 0;
}
