# esp32-autodirector

Firmware for two FutureProofHomes Satellite1 units that acoustically locate
the active speaker (GCC-PHAT direction-of-arrival on raw XMOS mic audio) and
report bearings to a host that fuses them into a room XY position for USB PTZ
camera direction. Design doc: [PLAN.md](PLAN.md).

## Layout

```
firmware/            ESP32-S3 application (ESP-IDF v5.x)
  main/              pipeline wiring + Kconfig (unit ID, WiFi, host, audio fmt)
  components/
    dsp_core/        portable DSP kernel: FFT, GCC-PHAT, VAD, tracker, chirp
    audio_capture/   I2S slave RX from the XU316 (stereo or TDM-4)
    reporter/        WiFi STA + UDP/JSON bearing reports
    calib/           NVS geometry store + auto-cal scaffolding
xmos/                XU316-side: 4-mic enablement patch + build instructions
host/logger.py       stub host: logs reports, triangulates two units
tests/host/          dsp_core unit tests, run on the dev machine (no HW)
```

## Quick start

```sh
# 1. DSP kernel tests (no hardware, just a C compiler)
make -C tests/host run

# 2. ESP32 firmware (needs ESP-IDF v5.x)
cd firmware
idf.py set-target esp32s3
idf.py menuconfig         # Auto-Director menu: WiFi, host IP, unit ID, pins
idf.py build flash monitor

# 3. Host logger
python3 host/logger.py --geometry geom.json
```

## Hardware prerequisites (Spike #1 — read PLAN.md first)

- Flash the XU316 with the raw bypass firmware
  (`satellite1_firmware_bypass`, see `xmos/README.md`). Stock = 2 raw mics
  (E/W); apply `xmos/0001-enable-4mic-capture.patch` for 4 (N/S/E/W).
- Verify the S3↔XU316 I2S pins against the Satellite1 schematic and set them
  in menuconfig — the defaults are placeholders.
- Measure the opposite-mic spacing on the HAT and set
  `ADF_MIC_SPACING_MM` — bearing accuracy depends on it.
