/* adf_dsp.h — Auto-Director DSP core.
 *
 * Pure portable C99 (no ESP-IDF / FreeRTOS dependencies) so the math can be
 * unit-tested on the host (see tests/host/). On-target glue lives in the other
 * components; this one is the firmware↔bench shared kernel.
 *
 * Conventions
 * -----------
 * Unit body frame: +x = East mic direction, +y = North mic direction (boresight,
 * pointing into the room when wall-mounted). Bearings are degrees CCW from +x,
 * so 90° = straight ahead. In 2-mic (E/W only) mode bearings are reported in
 * [0, 180] (front hemisphere); the rear mirror of bearing b is -b (mod 360).
 */
#ifndef ADF_DSP_H
#define ADF_DSP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ADF_SPEED_OF_SOUND_MPS 343.0f

/* ---------------------------------------------------------------- FFT ---- */
/* In-place iterative radix-2 complex FFT. n must be a power of two.
 * inverse=true applies the 1/n scale.
 * TODO(perf): swap for esp-dsp dsps_fft2r on target once benchmarked. */
void adf_fft(float *re, float *im, int n, bool inverse);

/* ----------------------------------------------------------- GCC-PHAT ---- */
typedef struct {
    float tdoa_samples;   /* delay of channel B relative to A, in samples;
                             > 0 means the wavefront hit A first. */
    float confidence;     /* 0..1, peak prominence in the search window. */
    float peak_value;     /* raw correlation peak (diagnostics). */
} adf_gcc_result_t;

/* GCC-PHAT TDOA between two equal-length frames (n power of two, <= 1024).
 * Applies Hann window + DC removal internally; whitening is restricted to
 * [band_lo_hz, band_hi_hz] (pass 0, 0 for full band) — out-of-band bins
 * carry no signal and PHAT would amplify their noise phase otherwise.
 * Searches |lag| <= max_lag on a 4x-oversampled correlation and refines the
 * peak with parabolic interpolation. Returns false on degenerate input. */
bool adf_gcc_phat(const float *a, const float *b, int n, float fs_hz,
                  float band_lo_hz, float band_hi_hz, int max_lag,
                  adf_gcc_result_t *out);

/* Max plausible |TDOA| in samples for a mic pair, plus margin. */
int adf_max_lag(float mic_spacing_m, float sample_rate_hz);

/* ------------------------------------------------------------- Bearing --- */
typedef struct {
    float bearing_deg;    /* primary bearing, [0, 360) */
    float bearing2_deg;   /* 2-mic mode: front-back mirror; 4-mic: unused (<0) */
    bool  ambiguous;      /* true in 2-mic mode */
} adf_bearing_t;

/* 2-mic (E/W) bearing from one TDOA. tdoa_ew_samples = delay of W relative
 * to E. Result confined to [0,180] with mirror in bearing2_deg. */
void adf_bearing_2mic(float tdoa_ew_samples, float mic_spacing_m,
                      float sample_rate_hz, adf_bearing_t *out);

/* 4-mic compass bearing from two orthogonal pair TDOAs:
 * tdoa_ew = delay of W rel. E (baseline along +x),
 * tdoa_ns = delay of S rel. N (baseline along +y). Unambiguous 360°. */
void adf_bearing_4mic(float tdoa_ew_samples, float tdoa_ns_samples,
                      float mic_spacing_m, float sample_rate_hz,
                      adf_bearing_t *out);

/* ----------------------------------------------------------------- VAD --- */
typedef struct {
    float noise_floor_db;   /* adaptive floor (energy dB) */
    float level_db;         /* last frame level */
    int   hangover;         /* frames of speech-hold remaining */
    int   hangover_frames;  /* config: hold after speech ends */
    float threshold_db;     /* config: dB above floor that counts as speech */
    float floor_min_db;     /* config: absolute silence floor */
    bool  initialized;
} adf_vad_t;

void adf_vad_init(adf_vad_t *v, float threshold_db, int hangover_frames);
/* Returns true while speech (incl. hangover). Updates v->level_db. */
bool adf_vad_update(adf_vad_t *v, const float *frame, int n);

/* ------------------------------------------------- Bearing tracker -------- */
/* Confidence-weighted circular EMA + hysteresis dead-band + silence hold. */
typedef struct {
    float vx, vy;            /* smoothed unit-vector accumulator */
    float alpha;             /* EMA coefficient (0..1], higher = snappier */
    float hysteresis_deg;    /* dead-band before the reported value moves */
    float reported_deg;      /* the stable output */
    int   silence_frames;    /* frames since last speech */
    int   hold_max_frames;   /* keep last bearing this long during silence */
    bool  valid;
} adf_tracker_t;

void adf_tracker_init(adf_tracker_t *t, float alpha, float hysteresis_deg,
                      int hold_max_frames);
/* Feed one speech-frame measurement. Returns current reported bearing. */
float adf_tracker_update(adf_tracker_t *t, float bearing_deg, float confidence);
/* Feed one silence frame; ages the hold. */
void adf_tracker_idle(adf_tracker_t *t);

/* Wrap-aware angular difference a-b in (-180, 180]. */
float adf_ang_diff(float a_deg, float b_deg);

/* --------------------------------------------------- Calibration chirp --- */
/* Linear sweep f0→f1 Hz over n samples at fs, Hann-tapered, amplitude<=1. */
void adf_chirp_gen(float *out, int n, float f0_hz, float f1_hz, float fs_hz);

/* Matched filter: cross-correlate frame (length n, power of two) against
 * template tmpl (length m <= n, zero-padded internally). Returns peak sample
 * offset of the template within the frame and a 0..1 score. */
bool adf_matched_filter(const float *frame, int n, const float *tmpl, int m,
                        int *peak_offset, float *score);

/* ------------------------------------------------------------- Helpers --- */
float adf_rms_db(const float *x, int n);

#ifdef __cplusplus
}
#endif
#endif /* ADF_DSP_H */
