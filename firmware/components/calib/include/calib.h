/* calib — unit geometry store + acoustic auto-cal scaffolding.
 *
 * Geometry = this unit's pose (x, y, theta) in the shared room frame,
 * persisted in NVS and included in host-side triangulation setup.
 *
 * Auto-cal split (PLAN.md): chirp matched-filter gives BEARING between units
 * (no clock sync needed). DISTANCE comes from manual entry (primary) or a
 * future round-trip echo measurement — never one-way time-of-flight.
 */
#ifndef CALIB_H
#define CALIB_H

#include <stdbool.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x_m;        /* room-frame position */
    float y_m;
    float theta_deg;  /* unit boresight (+y body axis) heading in room frame */
    bool valid;
} calib_geometry_t;

/* NVS-backed manual calibration (the primary path). */
esp_err_t calib_load(calib_geometry_t *out);
esp_err_t calib_store(const calib_geometry_t *g);

/* --- acoustic auto-cal scaffolding (build-order stage 5) -----------------
 * Listening side: run the matched filter over capture frames while the peer
 * unit plays the chirp; on detection, the per-pair TDOAs at that moment give
 * the bearing to the peer. Speaker playback is on the XMOS/DAC path, so the
 * emitting side is coordinated by the host ("unit A: play cal chirp"), not
 * by this module. TODO(stage 5): implement detect-and-report. */
esp_err_t calib_autocal_listen_start(void);
esp_err_t calib_autocal_listen_stop(void);

#ifdef __cplusplus
}
#endif
#endif /* CALIB_H */
