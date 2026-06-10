/* Central tuning knobs. Compile-time settings come from Kconfig
 * (idf.py menuconfig → "Auto-Director"); the values here are derived
 * constants and hardware placeholders awaiting Spike #1.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "sdkconfig.h"

/* ---- audio format (must match the XMOS bypass build) -------------------
 * Stock satellite1_firmware_bypass outputs 16 kHz, 2 ch (E/W).
 * The Spike #1b rebuild targets 4 ch; 48 kHz needs an XMOS decimator change
 * (see xmos/README.md). Keep these in lockstep with the flashed XMOS image. */
#define ADF_SAMPLE_RATE_HZ   CONFIG_ADF_SAMPLE_RATE_HZ
#define ADF_CHANNELS         CONFIG_ADF_CHANNELS
#define ADF_FRAME_LEN        1024            /* power of two */
#define ADF_HOP_LEN          (ADF_FRAME_LEN / 2)

/* Channel order on the wire.
 * 2ch (stock bypass, MIC_MAPPING "4,5"): 0=East, 1=West.
 * 4ch (Spike #1b, MIC_MAPPING "0,1,4,5"): 0=North, 1=South, 2=East, 3=West. */
#if ADF_CHANNELS == 2
#define ADF_CH_E 0
#define ADF_CH_W 1
#else
#define ADF_CH_N 0
#define ADF_CH_S 1
#define ADF_CH_E 2
#define ADF_CH_W 3
#endif

/* ---- geometry ----------------------------------------------------------
 * MEASURE IN SPIKE #1: center-to-center spacing of opposite mics on the HAT.
 * Default is a placeholder; bearing accuracy is wrong until this is real. */
#define ADF_MIC_SPACING_M    ((float)CONFIG_ADF_MIC_SPACING_MM / 1000.0f)

/* ---- I2S pins (S3 side of the XMOS link) --------------------------------
 * PLACEHOLDERS — verify against the Satellite1 core-board schematic
 * (Satellite1-Hardware repo) before first flash. XMOS is master. */
#define ADF_PIN_I2S_BCLK     CONFIG_ADF_PIN_I2S_BCLK
#define ADF_PIN_I2S_WS       CONFIG_ADF_PIN_I2S_WS
#define ADF_PIN_I2S_DIN      CONFIG_ADF_PIN_I2S_DIN
#define ADF_PIN_I2S_MCLK     (-1)

/* ---- DSP tuning ---------------------------------------------------------*/
#define ADF_VAD_THRESHOLD_DB   9.0f
#define ADF_VAD_HANGOVER       6      /* frames (~200 ms @ 32 ms hop) */
#define ADF_TRACK_ALPHA        0.25f
#define ADF_TRACK_HYST_DEG     8.0f
#define ADF_TRACK_HOLD_FRAMES  90     /* ~3 s hold during silence */
#define ADF_MIN_CONFIDENCE     0.15f  /* drop GCC peaks weaker than this */
#define ADF_GCC_BAND_LO_HZ     200.0f /* whitening band: speech, skip rumble */
#define ADF_GCC_BAND_HI_HZ     3800.0f

/* ---- reporting ----------------------------------------------------------*/
#define ADF_REPORT_PERIOD_MS   66     /* ~15 Hz during speech */

#endif /* APP_CONFIG_H */
