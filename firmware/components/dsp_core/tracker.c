/* Bearing tracker: confidence-weighted circular EMA + hysteresis dead-band.
 *
 * Smoothing happens on unit vectors (vx, vy) so 359° and 1° average to 0°,
 * not 180°. The reported value only moves when the smoothed estimate escapes
 * the dead-band — this is what keeps the camera from flip-flopping between
 * two alternating talkers. During silence the last bearing is held for
 * hold_max_frames, then the track is invalidated.
 */
#include "adf_dsp.h"

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void adf_tracker_init(adf_tracker_t *t, float alpha, float hysteresis_deg,
                      int hold_max_frames)
{
    t->vx = 0.0f;
    t->vy = 0.0f;
    t->alpha = alpha;
    t->hysteresis_deg = hysteresis_deg;
    t->reported_deg = 0.0f;
    t->silence_frames = 0;
    t->hold_max_frames = hold_max_frames;
    t->valid = false;
}

float adf_tracker_update(adf_tracker_t *t, float bearing_deg, float confidence)
{
    const float rad = bearing_deg * (float)M_PI / 180.0f;
    const float a = t->alpha * confidence;
    t->vx = (1.0f - a) * t->vx + a * cosf(rad);
    t->vy = (1.0f - a) * t->vy + a * sinf(rad);
    t->silence_frames = 0;

    float smooth = atan2f(t->vy, t->vx) * 180.0f / (float)M_PI;
    if (smooth < 0.0f) smooth += 360.0f;

    if (!t->valid) {
        t->reported_deg = smooth;
        t->valid = true;
    } else if (fabsf(adf_ang_diff(smooth, t->reported_deg)) >
               t->hysteresis_deg) {
        t->reported_deg = smooth;
    }
    return t->reported_deg;
}

void adf_tracker_idle(adf_tracker_t *t)
{
    if (!t->valid) {
        return;
    }
    if (++t->silence_frames > t->hold_max_frames) {
        t->valid = false;
        t->vx = 0.0f;
        t->vy = 0.0f;
    }
}
