/* I2S RX from XU316: std-stereo for 2ch, TDM for 4ch. ESP-IDF v5 driver.
 *
 * SPIKE #1 NOTES
 *  - Pin numbers in app_config.h are placeholders until read off the
 *    Satellite1 schematic (core board). The XMOS is bus master; the S3 is
 *    I2S slave RX.
 *  - Slot width on the wire is 32-bit; XMOS sends Q1.31 samples. We keep the
 *    top 16+ bits by scaling to float here.
 *  - If the 4ch XMOS build ends up on two stereo DOUT lines instead of one
 *    TDM line, this becomes two I2S RX channels — the public API is unchanged.
 */
#include "audio_capture.h"

#include <string.h>

#include "driver/i2s_std.h"
#include "driver/i2s_tdm.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "audio_capture";

static i2s_chan_handle_t s_rx;
static audio_capture_cfg_t s_cfg;
static int32_t *s_dma_buf;       /* hop_len * channels interleaved */
static float *s_frame[AUDIO_MAX_CHANNELS]; /* rolling frame per channel */

static const float Q31_SCALE = 1.0f / 2147483648.0f;

esp_err_t audio_capture_init(const audio_capture_cfg_t *cfg)
{
    s_cfg = *cfg;

    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_SLAVE);
    chan_cfg.dma_desc_num = 4;
    chan_cfg.dma_frame_num = (uint32_t)cfg->hop_len;
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, NULL, &s_rx), TAG,
                        "i2s_new_channel");

    if (cfg->channels <= 2) {
        i2s_std_config_t std = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG((uint32_t)cfg->sample_rate_hz),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
            .gpio_cfg = {
                .mclk = (cfg->pin_mclk >= 0) ? cfg->pin_mclk : I2S_GPIO_UNUSED,
                .bclk = cfg->pin_bclk,
                .ws = cfg->pin_ws,
                .dout = I2S_GPIO_UNUSED,
                .din = cfg->pin_din,
            },
        };
        ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_rx, &std), TAG,
                            "init std");
    } else {
        i2s_tdm_config_t tdm = {
            .clk_cfg = I2S_TDM_CLK_DEFAULT_CONFIG((uint32_t)cfg->sample_rate_hz),
            .slot_cfg = I2S_TDM_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_32BIT,
                I2S_TDM_SLOT0 | I2S_TDM_SLOT1 | I2S_TDM_SLOT2 | I2S_TDM_SLOT3),
            .gpio_cfg = {
                .mclk = (cfg->pin_mclk >= 0) ? cfg->pin_mclk : I2S_GPIO_UNUSED,
                .bclk = cfg->pin_bclk,
                .ws = cfg->pin_ws,
                .dout = I2S_GPIO_UNUSED,
                .din = cfg->pin_din,
            },
        };
        ESP_RETURN_ON_ERROR(i2s_channel_init_tdm_mode(s_rx, &tdm), TAG,
                            "init tdm");
    }

    s_dma_buf = heap_caps_malloc(
        (size_t)cfg->hop_len * (size_t)cfg->channels * sizeof(int32_t),
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(s_dma_buf, ESP_ERR_NO_MEM, TAG, "dma buf");

    for (int ch = 0; ch < cfg->channels; ch++) {
        /* Rolling frames can live in PSRAM; FFT scratch stays internal. */
        s_frame[ch] = heap_caps_calloc((size_t)cfg->frame_len, sizeof(float),
                                       MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_frame[ch]) {
            s_frame[ch] = calloc((size_t)cfg->frame_len, sizeof(float));
        }
        ESP_RETURN_ON_FALSE(s_frame[ch], ESP_ERR_NO_MEM, TAG, "frame buf");
    }

    return i2s_channel_enable(s_rx);
}

esp_err_t audio_capture_read(float *frames[AUDIO_MAX_CHANNELS])
{
    const int hop = s_cfg.hop_len;
    const int flen = s_cfg.frame_len;
    const int nch = s_cfg.channels;
    size_t want = (size_t)hop * (size_t)nch * sizeof(int32_t);
    size_t got = 0;

    esp_err_t err = i2s_channel_read(s_rx, s_dma_buf, want, &got,
                                     pdMS_TO_TICKS(1000));
    if (err != ESP_OK || got != want) {
        return (err == ESP_OK) ? ESP_ERR_TIMEOUT : err;
    }

    for (int ch = 0; ch < nch; ch++) {
        /* shift left by hop, append the deinterleaved new hop */
        memmove(s_frame[ch], s_frame[ch] + hop,
                (size_t)(flen - hop) * sizeof(float));
        float *dst = s_frame[ch] + (flen - hop);
        for (int i = 0; i < hop; i++) {
            dst[i] = (float)s_dma_buf[i * nch + ch] * Q31_SCALE;
        }
        memcpy(frames[ch], s_frame[ch], (size_t)flen * sizeof(float));
    }
    return ESP_OK;
}

void audio_capture_deinit(void)
{
    if (s_rx) {
        i2s_channel_disable(s_rx);
        i2s_del_channel(s_rx);
        s_rx = NULL;
    }
    free(s_dma_buf);
    s_dma_buf = NULL;
    for (int ch = 0; ch < AUDIO_MAX_CHANNELS; ch++) {
        free(s_frame[ch]);
        s_frame[ch] = NULL;
    }
}
