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
**not** expose direction-of-arrival — so we tap the **raw mic stream** (the
`satellite1_firmware_bypass` XMOS build, which bypasses the mic pipeline and forwards raw
mic to the S3) and compute the bearing ourselves on the S3. GCC-PHAT DoA on the S3 with
esp-dsp is a proven pattern.

> **Reality check (verified against vendor docs + firmware source):** stock XMOS firmware
> uses only **2 of the 4 mics** (East/West) — but repo inspection shows the limitation is
> **config, not hardware**: the PDM port (`XS1_PORT_4D`, DDR mode) already captures all four
> mics (North/South/East/West); the build simply maps `MIC_MAPPING "4, 5"` (E,W) into a
> 2-channel pipeline and discards N/S. Enabling 4-mic raw is a **bounded firmware change we
> own** (mic mapping + count + 4-ch transport to the S3), not a wait on the vendor. Bypass
> mode (`appconfPIPELINE_BYPASS=1`) skips AEC/NS/AGC (raw = noisier). Ship-target remains
> 2-mic + front-back disambiguation; 4-mic is a planned spike, not a dependency.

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

**Front-back ambiguity → triangulation.** A 2-mic unit produces a bearing that is
front-back ambiguous, so two units yield **up to 4 candidate intersections**. Resolving
assumption: **units are wall-mounted facing into the room**, so the rear hemisphere is a
wall and the host **rejects back-hemisphere solutions**, collapsing to the real talker. In
2-mic mode the optional `bearing2_deg` is typically the **front-back mirror** of the primary
bearing, *not* a second talker — the host treats it as such.

## Firmware components (ESP-IDF, per unit)
1. **XMOS bring-up / raw-audio tap** — flash the Satellite1-XMOS raw-stream variant so the
   XU316 outputs raw per-mic channels; ESP32-S3 reads them over **I2S in TDM mode**
   (`i2s_channel_init_std/tdm_mode`, ESP-IDF I2S driver). Start with the 2 active mics;
   design the slot config for 4 (TDM, 4×32-bit slots) from day one — the 4-mic XMOS rebuild
   is Spike #1b (our change, see reality check), so the S3 side should be 4-ch-ready.
   Spike #1 must first **confirm how many raw channels actually arrive and at what rate**,
   and **measure the inter-mic spacing** (needed to predict angular resolution, below).
   Control/handshake to the XU316 (SPI/UART per Satellite1 schematics) — **hardware spike #1**.
   Note: bypass disables AEC/NS/AGC, so VAD and DoA run on raw, un-denoised mics (see #3/#4).
2. **Audio front end** — DMA-driven I2S read into PSRAM ring buffer, deinterleave channels,
   DC removal, windowing. **Capture raw at 48 kHz** (the hardware audio path supports it):
   at 16 kHz one sample ≈ 21 mm of path difference, so with a few-cm mic spacing the integer
   TDOA spans only ~1–3 samples before interpolation — 48 kHz ~3×'s the resolution feeding
   GCC-PHAT's parabolic interpolation. Frames of 512–1024 samples. Keep the **raw ring buffer
   in PSRAM but run FFT working buffers from internal SRAM** (esp-dsp wants aligned internal
   RAM and PSRAM is slower).
3. **VAD gate** — energy/zero-crossing (or a light spectral VAD) so DoA only runs on speech;
   suppresses HVAC/keyboard noise driving false bearings. Because bypass removes XMOS NS, the
   **VAD energy thresholds must be tuned against real room HVAC noise**. Also: with no AEC a
   unit **cannot localize while its own speaker is playing** — gate DoA off during local
   playback (fine for A↔B cal, where the listener is silent).
4. **DoA estimator** — **GCC-PHAT** via **esp-dsp** FFT (`dsps_fft2r`/`dsps_fft4r`): FFT both
   channels, whiten cross power spectrum, IFFT, parabolic-interpolate the peak → sub-sample
   TDOA → bearing angle. (2 mics → 1 axis w/ front-back ambiguity, fine for wall mount.)
   Emit top-1 (optionally top-2) peak. **4 mics (N/S/E/W compass pairs) → unambiguous 2D
   azimuth** via two orthogonal GCC-PHAT pairs — enabled by the Spike #1b rebuild. Achievable
   angular accuracy is a function of **mic spacing × sample rate** (both pinned in Spike #1),
   so compute the theoretical resolution before committing to the ±5–10° target.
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
- **Acoustic auto-cal (bearing only):** unit A emits a known chirp (linear sweep) through its
  25 W speaker; unit B detects it (matched filter) → **relative bearing**; repeat A↔B. This
  needs **no clock sync** and is the reliable part. Then a **guided anchor step**: "speak from
  the head of the table" sets the room's forward axis.
- **Inter-unit distance — the hard part:** one-way chirp time-of-flight is **unmeasurable
  without synchronized clocks** (3 m ≈ 8.7 ms; ±0.5 m needs ±1.5 ms timing the units don't
  share). Two viable options: (a) **round-trip echo timing** — A chirps → B replies with a
  known signal → A measures round-trip and subtracts a *calibrated turnaround latency*; or
  (b) **manual entry**. **Make manual the primary path for distance**; auto-cal is
  authoritative for bearing/orientation. Output: each unit's (x,y,θ) in a shared frame, stored
  in NVS, shared with host.
- **Manual fallback:** user enters each unit's (x,y) + facing angle (e.g. two known corners)
  via the config interface; skips DSP cal entirely.
- Host receives the calibrated geometry so its bearing-intersection math is grounded.

## Out of scope (host side, user owns)
Face recognition, lip-activity disambiguation of "who is *actually* talking", USB PTZ (UVC/
VISCA) control, and camera-switching/best-image logic. Firmware just feeds clean bearings +
geometry.

## Key risks / spikes before heavy build
1. **Raw-mic tap** — confirm `satellite1_firmware_bypass` delivers time-aligned multichannel
   over I2S/TDM to the S3 at a usable rate, **how many channels** it actually yields (likely
   2 today), the **mic spacing**, and the S3-side control handshake. Delivering **4**
   time-aligned channels may be **impossible on current vendor firmware**. *(Spike #1 —
   make-or-break.)*
2. **2-mic ambiguity & resolution** — validate wall-mounted bearing accuracy is good enough
   (±5–10°); accuracy is bounded by mic-spacing × sample-rate, so confirm the budget at
   48 kHz before committing to the target.
3. **CPU/latency** — GCC-PHAT + FFT per frame within budget for ~0.5–1.5 s end-to-end
   reaction; tune frame size / hop.
4. **Auto-cal distance** — one-way chirp ToF needs clock sync the units lack; rely on manual
   distance entry (or round-trip echo timing), with auto-cal handling bearing/orientation.
5. **4-mic enablement** — all 4 mics are already captured by the XMOS mic-array hardware
   (4-bit DDR PDM port); enabling them is a firmware change in our control: set
   `MIC_MAPPING "0, 1, 4, 5"` + `MIC_ARRAY_CONFIG_MIC_COUNT=4` in the bypass build and
   widen the XMOS→S3 transport to 4 channels (two I2S DOUT lines exist). Compile/flash
   needs the XMOS XTC toolchain + hardware — treat as **Spike #1b**. Until validated,
   2-mic + front-back disambiguation remains the shipping target.

## Build order
1. Spike #1: raw audio from XU316 → S3 over I2S/TDM (single unit, dump to host, eyeball it).
   **Pin down channel count + mic spacing + rate here** — everything downstream depends on it.
   Spike #1b: rebuild `satellite1_firmware_bypass` with 4-mic mapping (`{0,1,4,5}`) and
   confirm 4 raw channels reach the S3; fall back to stock 2-ch bypass if blocked.
2. Single-unit DoA: VAD + GCC-PHAT, live bearing readout, accuracy bench test.
3. Networking + report protocol to a stub host logger.
4. Smoothing/hysteresis tuning with real conversation.
5. Two-unit + calibration (manual first, then acoustic auto-cal).
6. OTA/provisioning/diagnostics hardening.

## Verification
- **Spike:** capture raw 2-ch from XU316, inspect waveforms are time-aligned (host scope/plot);
  record the actual channel count, mic spacing, and sample rate, then compute the theoretical
  angular resolution and sanity-check the ±5–10° target against it.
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
- Satellite1 XMOS firmware (`satellite1_firmware_bypass` = raw tap): https://github.com/FutureProofHomes/Satellite1-XMOS
- Satellite1 hardware/schematics + docs: https://docs.futureproofhomes.net/satellite1-introduction/
- ESP-IDF I2S (TDM) driver: https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-reference/peripherals/i2s.html
- esp-dsp (FFT): https://github.com/espressif/esp-dsp
- Worked GCC-PHAT DoA on ESP32-S3: https://prometeo.blog/en/practical-case-beamforming-doa-on-esp32-s3-i2s-inmp441/
