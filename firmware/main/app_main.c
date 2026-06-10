/* Auto-Director satellite firmware — main pipeline.
 *
 *   I2S capture (XMOS raw mics)
 *     -> VAD gate
 *     -> GCC-PHAT TDOA per mic pair (E/W, plus N/S in 4ch mode)
 *     -> bearing
 *     -> tracker (smoothing + hysteresis + silence hold)
 *     -> UDP/JSON report to host (~15 Hz during speech)
 *
 * Build order stage 2-3 (PLAN.md): single-unit DoA + report protocol.
 * Calibration auto-cal and OTA/provisioning are later stages.
 */
#include <assert.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "adf_dsp.h"
#include "app_config.h"
#include "audio_capture.h"
#include "calib.h"
#include "reporter.h"

static const char *TAG = "autodirector";

static float *s_frames[AUDIO_MAX_CHANNELS];

static void pipeline_task(void *arg)
{
    adf_vad_t vad;
    adf_tracker_t tracker;
    adf_vad_init(&vad, ADF_VAD_THRESHOLD_DB, ADF_VAD_HANGOVER);
    adf_tracker_init(&tracker, ADF_TRACK_ALPHA, ADF_TRACK_HYST_DEG,
                     ADF_TRACK_HOLD_FRAMES);

    const int max_lag = adf_max_lag(ADF_MIC_SPACING_M, ADF_SAMPLE_RATE_HZ);
    ESP_LOGI(TAG, "pipeline: %d ch @ %d Hz, frame %d, max_lag %d samples",
             ADF_CHANNELS, ADF_SAMPLE_RATE_HZ, ADF_FRAME_LEN, max_lag);

    int64_t last_report_us = 0;

    for (;;) {
        if (audio_capture_read(s_frames) != ESP_OK) {
            ESP_LOGW(TAG, "capture timeout");
            continue;
        }

        const bool speech =
            adf_vad_update(&vad, s_frames[ADF_CH_E], ADF_FRAME_LEN);

        adf_bearing_t bearing = {0};
        float conf = 0.0f;
        bool have_bearing = false;

        if (speech) {
            adf_gcc_result_t ew;
            if (adf_gcc_phat(s_frames[ADF_CH_E], s_frames[ADF_CH_W],
                             ADF_FRAME_LEN, ADF_SAMPLE_RATE_HZ,
                             ADF_GCC_BAND_LO_HZ, ADF_GCC_BAND_HI_HZ,
                             max_lag, &ew) &&
                ew.confidence >= ADF_MIN_CONFIDENCE) {
#if ADF_CHANNELS == 4
                adf_gcc_result_t ns;
                if (adf_gcc_phat(s_frames[ADF_CH_N], s_frames[ADF_CH_S],
                                 ADF_FRAME_LEN, ADF_SAMPLE_RATE_HZ,
                                 ADF_GCC_BAND_LO_HZ, ADF_GCC_BAND_HI_HZ,
                                 max_lag, &ns) &&
                    ns.confidence >= ADF_MIN_CONFIDENCE) {
                    adf_bearing_4mic(ew.tdoa_samples, ns.tdoa_samples,
                                     ADF_MIC_SPACING_M, ADF_SAMPLE_RATE_HZ,
                                     &bearing);
                    conf = 0.5f * (ew.confidence + ns.confidence);
                    have_bearing = true;
                }
#else
                adf_bearing_2mic(ew.tdoa_samples, ADF_MIC_SPACING_M,
                                 ADF_SAMPLE_RATE_HZ, &bearing);
                conf = ew.confidence;
                have_bearing = true;
#endif
            }
        }

        if (have_bearing) {
            adf_tracker_update(&tracker, bearing.bearing_deg, conf);
        } else {
            adf_tracker_idle(&tracker);
        }

        /* Report while the track is alive, throttled to ~15 Hz. */
        const int64_t now = esp_timer_get_time();
        if (tracker.valid &&
            now - last_report_us > (int64_t)ADF_REPORT_PERIOD_MS * 1000) {
            last_report_us = now;
            report_t r = {
                .bearing_deg = tracker.reported_deg,
                .bearing2_deg = bearing.ambiguous ? bearing.bearing2_deg
                                                  : -1.0f,
                .confidence = conf,
                .vad = speech,
                .level_db = vad.level_db,
            };
            if (reporter_send(&r) != ESP_OK) {
                ESP_LOGW(TAG, "report send failed");
            }
        }
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    calib_geometry_t geom;
    ESP_ERROR_CHECK(calib_load(&geom));
    if (geom.valid) {
        ESP_LOGI(TAG, "geometry: x=%.2f y=%.2f theta=%.1f", (double)geom.x_m,
                 (double)geom.y_m, (double)geom.theta_deg);
    } else {
        ESP_LOGW(TAG, "no calibration stored — host triangulation needs it");
    }

    reporter_cfg_t rcfg = {
        .unit_id = CONFIG_ADF_UNIT_ID,
        .host_ip = CONFIG_ADF_HOST_IP,
        .host_port = CONFIG_ADF_HOST_PORT,
    };
    ESP_ERROR_CHECK(reporter_init(&rcfg));

    audio_capture_cfg_t acfg = {
        .sample_rate_hz = ADF_SAMPLE_RATE_HZ,
        .channels = ADF_CHANNELS,
        .frame_len = ADF_FRAME_LEN,
        .hop_len = ADF_HOP_LEN,
        .pin_bclk = ADF_PIN_I2S_BCLK,
        .pin_ws = ADF_PIN_I2S_WS,
        .pin_din = ADF_PIN_I2S_DIN,
        .pin_mclk = ADF_PIN_I2S_MCLK,
    };
    ESP_ERROR_CHECK(audio_capture_init(&acfg));

    for (int ch = 0; ch < ADF_CHANNELS; ch++) {
        s_frames[ch] = malloc(ADF_FRAME_LEN * sizeof(float));
        assert(s_frames[ch]);
    }

    xTaskCreatePinnedToCore(pipeline_task, "pipeline", 16384, NULL, 5, NULL,
                            1);
}
