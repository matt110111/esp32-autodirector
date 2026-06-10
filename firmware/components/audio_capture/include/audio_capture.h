/* audio_capture — I2S RX from the XMOS XU316 into deinterleaved float frames.
 *
 * The XU316 is I2S master (BCLK/LRCLK come from it); the S3 runs I2S in slave
 * RX. 2-channel mode = stock `satellite1_firmware_bypass` (standard stereo
 * I2S, E/W raw mics). 4-channel mode = the Spike #1b XMOS rebuild (TDM,
 * 4x32-bit slots, N/S/E/W).
 *
 * Frames overlap: each read returns the latest FRAME_LEN samples per channel,
 * advanced by HOP_LEN — the shape GCC-PHAT wants.
 */
#ifndef AUDIO_CAPTURE_H
#define AUDIO_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AUDIO_MAX_CHANNELS 4

typedef struct {
    int sample_rate_hz;     /* must match XMOS appconfI2S_AUDIO_SAMPLE_RATE */
    int channels;           /* 2 (stock bypass) or 4 (Spike #1b build) */
    int frame_len;          /* power of two, e.g. 1024 */
    int hop_len;            /* e.g. frame_len / 2 */
    /* Pins: S3 side of the XMOS I2S link. VERIFY AGAINST SCHEMATIC in
     * Spike #1 (Satellite1-Hardware repo, core board rev for your unit). */
    int pin_bclk;
    int pin_ws;
    int pin_din;
    int pin_mclk;           /* -1 if the S3 doesn't receive MCLK */
} audio_capture_cfg_t;

esp_err_t audio_capture_init(const audio_capture_cfg_t *cfg);

/* Blocks until a new hop is available, then fills frames[ch][frame_len]
 * (caller-owned buffers) with the current overlapped frame per channel.
 * Returns ESP_ERR_TIMEOUT on I2S underrun. */
esp_err_t audio_capture_read(float *frames[AUDIO_MAX_CHANNELS]);

void audio_capture_deinit(void);

#ifdef __cplusplus
}
#endif
#endif /* AUDIO_CAPTURE_H */
