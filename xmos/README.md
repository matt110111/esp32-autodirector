# XMOS (XU316) side — raw-mic firmware for the Auto-Director

The ESP32 firmware in `../firmware` needs **raw, time-aligned per-mic audio**
from the XU316. The vendor repo already provides most of this.

Upstream: https://github.com/FutureProofHomes/Satellite1-XMOS

## What exists upstream (verified by source inspection, 2026-06)

| Fact | Where |
|---|---|
| Bypass build (`satellite1_firmware_bypass`) skips AEC/IC/NS/AGC and forwards raw mic | `satellite-xmos-firmware/satellite1.cmake` sets `appconfPIPELINE_BYPASS=1`; skip flags in `src/app_conf.h` |
| All **4 mics are captured in hardware** (4-bit DDR PDM port) | `bsp_config/SATELLITE1/SATELLITE1.xn` (`XS1_PORT_4D` = `PORT_PDM_DATA`), `MIC_ARRAY_CONFIG_USE_DDR=1` |
| Mic positions are named **North(0), South(1), East(4), West(5)** | comment block in `bsp_config/SATELLITE1/SATELLITE1.cmake` |
| Stock build keeps only **E/W** (`MIC_MAPPING "4, 5"`, `MIC_COUNT=2`) | same file |
| Link to ESP32 = **one stereo I2S line** (2nd line feeds the DAC) | `src/main.c` (`rtos_i2s_tx` → ESP32, `rtos_i2s_tx_1` → DAC), `appconfI2S_AUDIO_OUTPUTS=2` |
| Pipeline rate fixed at **16 kHz** (PDM 3.072 MHz decimated) | `src/app_conf.h` (`appconfAUDIO_PIPELINE_SAMPLE_RATE 16000`) |

## Step 0 — stock 2-mic raw (no changes; do this first)

Flash the upstream `satellite1_firmware_bypass` target. The ESP32 then
receives raw E/W at 16 kHz over stereo I2S → matches
`CONFIG_ADF_CHANNELS=2` in the ESP32 firmware. This is Spike #1.

Build (XTC tools 15.3.1, see upstream README for the exact flow):

```sh
cmake -B build --toolchain xmos_cmake_toolchain/xs3a.cmake
cd build && make satellite1_firmware_bypass
```

## Step 1 — 4-mic capture (Spike #1b, patch provided)

```sh
git apply 0001-enable-4mic-capture.patch
```

Changes `bsp_config/SATELLITE1/SATELLITE1.cmake`:
`MIC_MAPPING "0, 1, 4, 5"` (N,S,E,W) and `MIC_ARRAY_CONFIG_MIC_COUNT=4`.
The pipeline channel count follows automatically
(`appconfAUDIO_PIPELINE_CHANNELS = MIC_ARRAY_CONFIG_MIC_COUNT`).

**Only flash bypass targets with this applied** — the reference (AEC/IC)
pipelines hard-assume 2 mic channels and will misbehave or fail to build.

## Step 2 — 4-channel transport to the ESP32 (open spike work)

Capture is 4-ch after Step 1, but the ESP32-facing I2S line is stereo:
`src/main.c` picks 2 of the pipeline channels and `rtos_i2s_tx`s them.
Options, in order of preference:

1. **TDM-4 on the ESP32 line.** Reconfigure the rtos_i2s driver instance for
   4 slots per LRCLK frame on the existing line. ESP32 side is already
   TDM-ready (`firmware/components/audio_capture`, `CONFIG_ADF_CHANNELS=4`).
   Touchpoints: `bsp_config/SATELLITE1/platform/platform_init.c` (i2s_init),
   the framework rtos i2s driver config, and the `tmp[j][0][ch]` packing in
   `src/main.c` audio_pipeline_output.
2. **Double-rate stereo mux.** Run the link at 2× LRCLK and interleave
   (N,S)/(E,W) pairs on alternate frames. No driver change, but fragile and
   needs demuxing on the S3 — fallback only.

While Step 2 is unproven, the 4-mic patch is still useful: bypass output
channels 0/1 carry N/S (first two mapped mics), so you can validate the
N/S pair end-to-end by flashing the patched build and running the ESP32 in
2-ch mode before committing to the TDM work.

## Step 3 (optional, accuracy) — 48 kHz raw

PLAN.md recommends 48 kHz capture to 3× TDOA resolution. The mic-array
decimates PDM 3.072 MHz → 16 kHz; a 48 kHz output means a /64 decimation
config (`lib_mic_array` filter) plus `appconfAUDIO_PIPELINE_SAMPLE_RATE` /
I2S clock changes. Do this only after Steps 0–2 are solid; 16 kHz with the
4× oversampled GCC-PHAT interpolation may already meet the ±5–10° target —
measure first (tests/host shows <0.1 sample TDOA error on clean signals).

## Not buildable in this repo

XMOS builds need the XTC toolchain + the upstream repo with submodules; this
directory only carries the patch and instructions. Flash + scope validation
happens on hardware (PLAN.md Spike #1/#1b).
