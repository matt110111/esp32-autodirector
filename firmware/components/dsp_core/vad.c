/* Energy VAD with adaptive noise floor.
 *
 * Floor tracking: fast decay toward quieter frames, slow rise toward louder
 * ones, so the floor follows the room (HVAC drone) but speech bursts don't
 * drag it up. Speech = level above floor by threshold_db, with hangover so
 * inter-word gaps don't drop the gate. Raw mics (bypass firmware = no XMOS
 * noise suppression), so the threshold is a tuning point on real hardware.
 */
#include "adf_dsp.h"

#define FLOOR_RISE_ALPHA  0.005f  /* per frame, when frame is louder */
#define FLOOR_FALL_ALPHA  0.10f   /* per frame, when frame is quieter */

void adf_vad_init(adf_vad_t *v, float threshold_db, int hangover_frames)
{
    v->noise_floor_db = -60.0f;
    v->level_db = -90.0f;
    v->hangover = 0;
    v->hangover_frames = hangover_frames;
    v->threshold_db = threshold_db;
    v->floor_min_db = -75.0f;
    v->initialized = false;
}

bool adf_vad_update(adf_vad_t *v, const float *frame, int n)
{
    const float level = adf_rms_db(frame, n);
    v->level_db = level;

    if (!v->initialized) {
        v->noise_floor_db = level;
        v->initialized = true;
    } else if (level > v->noise_floor_db) {
        v->noise_floor_db += (level - v->noise_floor_db) * FLOOR_RISE_ALPHA;
    } else {
        v->noise_floor_db += (level - v->noise_floor_db) * FLOOR_FALL_ALPHA;
    }
    if (v->noise_floor_db < v->floor_min_db) {
        v->noise_floor_db = v->floor_min_db;
    }

    const bool speech = level > v->noise_floor_db + v->threshold_db;
    if (speech) {
        v->hangover = v->hangover_frames;
        return true;
    }
    if (v->hangover > 0) {
        v->hangover--;
        return true;
    }
    return false;
}
