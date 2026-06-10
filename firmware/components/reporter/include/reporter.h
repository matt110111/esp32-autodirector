/* reporter — WiFi STA + UDP/JSON bearing reports to the host.
 *
 * Wire format (the stable firmware↔host contract, PLAN.md component #7):
 *   {"unit":"A","seq":42,"t_ms":123456,"bearing_deg":83.2,"bearing2_deg":276.8,
 *    "conf":0.87,"vad":1,"level_db":-23.4}
 * bearing2_deg is present only in 2-mic (ambiguous) mode and is the
 * front-back mirror of bearing_deg — not a second talker.
 */
#ifndef REPORTER_H
#define REPORTER_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const char *unit_id;    /* "A" or "B" */
    const char *host_ip;
    uint16_t host_port;
} reporter_cfg_t;

typedef struct {
    float bearing_deg;
    float bearing2_deg;   /* < 0 = omit from JSON */
    float confidence;
    bool vad;
    float level_db;
} report_t;

/* Connects WiFi STA (creds from Kconfig) and opens the UDP socket. Blocks
 * until association or timeout. */
esp_err_t reporter_init(const reporter_cfg_t *cfg);

esp_err_t reporter_send(const report_t *r);

#ifdef __cplusplus
}
#endif
#endif /* REPORTER_H */
