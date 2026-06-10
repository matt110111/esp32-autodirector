# ESP32 Auto-Director — Firmware Plan

## Context
Build firmware for **two FutureProofHomes Satellite1 units** in a conference room that
acoustically locate the *active speaker*, triangulate a rough room XY, and report it to a
central host. The host (out of scope) runs face recognition, drives the USB PTZ cameras, and
chooses the best camera/framing. This plan covers **only the two satellites**: audio capture,
on-device direction-finding, inter-unit calibration, and the position-report protocol the
host consumes.

Why this shape: each Satellite1 already has an ESP32-S3 (240 MHz, 8 MB PSRAM), an XMOS XU316
audio HAT, and a **4-mic far-field array**. The XU316 stock firmware does AEC/NS/AGC but does
**not** expose direction-of-arrival — so we tap the **raw mic stream** (a supported XMOS
firmware variant) and compute the bearing ourselves on the S3. GCC-PHAT DoA on the S3 with
esp-dsp is a proven pattern.

## Decisions (confirmed with user)
- **DoA runs on each satellite** (GCC-PHAT on its own mics) → no cross-device clock sync.
- **Custom ESP-IDF firmware** (not ESPHome) → full control of the audio path + DSP timing.
- **Calibration: acoustic auto-cal with manual fallback.**
- **Scope: full two-unit system**, host PC planned.

## System architecture
```
Satellite1 #A ─┐  (WiFi/UDP: bearing+conf+VAD)
               ├──► Host PC ──► fuse 2 bearings → room XY ──► face rec / PTZ / camera switch
Satellite1 #B ─┘                                                        (OUT OF SCOPE)
```
Each unit is self-contained: it finds the angle to the dominant voice relative to its own
body, and the host intersects the two angles. Units never need a shared clock.

## Firmware components (ESP-IDF, per unit)
1. **XMOS bring-up / raw-audio tap** — flash the Satellite1-XMOS raw-stream variant so the
   XU316 outputs raw per-mic channels; ESP32-S3 reads them over **I2S in TDM mode**
   (`i2s_channel_init_std/tdm_mode`, ESP-IDF I2S driver). Start with the 2 active mics;
   design the slot config for 4 (TDM, 4×32-bit slots) so 4-mic drops in later.
   Control/handshake to the XU316 (SPI/UART per Satellite1 schematics) — **hardware spike #1**.
2. **Audio front end** — DMA-driven I2S read into PSRAM ring buffer, deinterleave channels,
   DC removal, windowing. ~16 kHz, frames of 512–1024 samples.
3. **VAD gate** — energy/zero-crossing (or a light spectral VAD) so DoA only runs on speech;
   suppresses HVAC/keyboard noise driving false bearings.
4. **DoA estimator** — **GCC-PHAT** via **esp-dsp** FFT (`dsps_fft2r`/`dsps_fft4r`): FFT both
   channels, whiten cross power spectrum, IFFT, parabolic-interpolate the peak → sub-sample
   TDOA → bearing angle. (2 mics → 1 axis w/ front-back ambiguity, fine for wall mount;
   4 mics later → unambiguous 2D.) Emit top-1 (optionally top-2) peak.
5. **Smoothing/hysteresis** — temporal median + dead-band so the bearing (and thus the camera)
   doesn't flip-flop between two talkers; hold last good bearing during silence.
6. **Calibration module** (see below).
7. **Network/report** — WiFi STA; emit a compact UDP/JSON message to the host:
   `{unit_id, seq, t_ms, bearing_deg, confidence, vad, level, [bearing2_deg]}` at ~10–20 Hz
   during speech. Define this as the stable **firmware↔host contract**.
8. **Provisioning/OTA/diagnostics** — WiFi creds + host IP via NVS (BLE or serial config);
   OTA partition; a debug stream (raw correlation/peak) for tuning.

## Calibration module (auto + manual)
Triangulation needs each unit's position + facing in a room frame.
- **Acoustic auto-cal:** unit A emits a known chirp (linear sweep) through its 25 W speaker;
  unit B detects it (matched filter) → relative bearing + (coarse) inter-unit distance via
  chirp time-of-flight; repeat A↔B. Then a **guided anchor step**: "speak from the head of
  the table" sets the room's forward axis. Output: each unit's (x,y,θ) in a shared frame,
  stored in NVS, shared with host.
- **Manual fallback:** user enters each unit's (x,y) + facing angle (e.g. two known corners)
  via the config interface; skips DSP cal entirely.
- Host receives the calibrated geometry so its bearing-intersection math is grounded.

## Out of scope (host side, user owns)
Face recognition, lip-activity disambiguation of "who is *actually* talking", USB PTZ (UVC/
VISCA) control, and camera-switching/best-image logic. Firmware just feeds clean bearings +
geometry.

## Key risks / spikes before heavy build
1. **Raw-mic tap** — confirm the XMOS raw-stream variant delivers time-aligned multichannel
   over I2S/TDM to the S3 at usable rate, and the S3-side control handshake. *(Spike #1 —
   make-or-break.)*
2. **2-mic ambiguity** — validate wall-mounted bearing accuracy is good enough (±5–10°).
3. **CPU/latency** — GCC-PHAT + FFT per frame within budget for ~0.5–1.5 s end-to-end
   reaction; tune frame size / hop.
4. **Auto-cal robustness** — chirp TOF over a few meters is coarse; manual fallback covers it.

## Build order
1. Spike #1: raw audio from XU316 → S3 over I2S/TDM (single unit, dump to host, eyeball it).
2. Single-unit DoA: VAD + GCC-PHAT, live bearing readout, accuracy bench test.
3. Networking + report protocol to a stub host logger.
4. Smoothing/hysteresis tuning with real conversation.
5. Two-unit + calibration (manual first, then acoustic auto-cal).
6. OTA/provisioning/diagnostics hardening.

## Verification
- **Spike:** capture raw 2-ch from XU316, inspect waveforms are time-aligned (host scope/plot).
- **DoA bench:** speaker at known angles (0°, ±30°, ±60°); confirm reported bearing within
  ±5–10°; sweep distance 1–4 m.
- **Two-unit triangulation:** known room positions; have a person speak from marked seats;
  confirm fused XY lands within ~0.5 m on the host-side logger.
- **Conversation test:** two talkers alternating; confirm bearing tracks the active speaker
  with hysteresis (no rapid flip-flop), reaction < ~1.5 s.
- **Calibration test:** run acoustic auto-cal, compare derived (x,y,θ) to tape-measured truth;
  verify manual override path produces correct triangulation.

## Reference material
- Satellite1 ESPHome firmware: https://github.com/FutureProofHomes/Satellite1-ESPHome
- Satellite1 XMOS firmware (raw-stream variant): https://github.com/FutureProofHomes/Satellite1-XMOS
- Satellite1 hardware/schematics + docs: https://docs.futureproofhomes.net/satellite1-introduction/
- ESP-IDF I2S (TDM) driver: https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/i2s.html
- esp-dsp (FFT): https://github.com/espressif/esp-dsp
- Worked GCC-PHAT DoA on ESP32-S3: https://prometeo.blog/en/practical-case-beamforming-doa-on-esp32-s3-i2s-inmp441/
