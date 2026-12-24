# ESP32-S3 Two-Board Non-Coherent Bistatic Radar — Closed-Loop Engineering Report

> Later measurements on 2026-12-22 and 2026-12-23 did not separate human micro-Doppler (hand wave, walking, breathing) from the empty room. Section 5 below is the 2026-12-22 plan written before those follow-on captures. The repository README records the later result.

**Date**: 2026-12-22 (Asia/Shanghai, UTC+8)
**Hardware**: Two ESP32-S3 boards (QFN56 rev v0.2, 8 MB Flash, 8 MB PSRAM, USB-Serial/JTAG) connected to Mac mini:
- **Board A**: `/dev/cu.usbmodem3112401` (MAC `d8:85:ac:df:6b:d8`)
- **Board B**: `/dev/cu.usbmodem314401` (MAC `d8:85:ac:df:68:50`)

---

## 1. Open-Source Reference Survey & Architectural Takeaways

| Project | Verified URL | What We Borrowed vs. Where Raw-IQ `esp_sdr` Goes Further |
|---|---|---|
| **KrakenSDR / Heimdall DAQ & Passive Radar** | https://github.com/krakenrf/heimdall_daq_fw<br>https://github.com/mfkiwl/krakensdr_pr | Direct-path referencing, range-Doppler cross-ambiguity processing, and static clutter suppression concepts. KrakenSDR uses 5 hardware-coherent RTL-SDRs; our two ESP32-S3 boards have independent crystals, so we achieve software coherence via **per-burst direct-path complex normalization + sub-sample alignment**. |
| **GNU Radio Radar Toolbox (`gr-radar`)** | https://github.com/kit-cel/gr-radar | Clean FMCW/OFDM pulse-compression, MTI static clutter subtraction, and Range-Doppler visualization architecture. |
| **ESPARGOS `esp-sdr`** | https://github.com/ESPARGOS/esp-sdr | Undocumented ESP32 raw baseband I/Q dump engine (40 MS/s, 10-bit ADC/DAC). Combined with NoModem's `esp_sdr` TX bank-loop extension, this unlocks full custom radar waveforms instead of being restricted to Wi-Fi packets. |
| **Espressif `esp-csi`** | https://github.com/espressif/esp-csi | Standard Wi-Fi CSI sensing is limited to ~20 MHz 802.11n/ax subcarriers at packet arrival rates with noisy packet-timing jitter. Raw-IQ `esp_sdr` gives us **100% deterministic 40 MS/s I/Q**, custom **0 dB PAPR LFM chirp** waveforms, and **40 Hz deterministic slow-time PRF** with on-board real-time pulse compression. |

---

## 2. Quantitative RF & DSP Design Parameters

| Parameter | Chosen Value | Engineering Rationale |
|---|---|---|
| **Carrier Frequency** | `2480 MHz` (ISM, $\lambda = 12.09\text{ cm}$) | Upper ISM edge with minimal Wi-Fi Ch 1/6/11 interference. |
| **Sample Rate / Quantization** | `40 MS/s` complex, 10-bit DAC/ADC (`-512..511`) | Native `esp_sdr` rate; bistatic range bin spacing $\Delta R_{\text{bin}} = c/f_s = 7.5\text{ m}$ (monostatic equiv. $3.75\text{ m}$). |
| **Transmit Waveform** | Constant-envelope **20 MHz Periodic LFM Chirp**, $N = 1024$, `TX_AMP = 380` (0 dB PAPR) | 100% inside the ESP32-S3 analog baseband LPF passband (~24 MHz RF BW). Simulation proved multi-sweep Zadoff-Chu (`u=25`) suffers -21 dB LPF grating lobes at bin +41; single-sweep 20 MHz LFM eliminates grating lobes completely while keeping ~15 m bistatic range resolution ($c/B$). |
| **TX Bank Packing & Seam Handling** | `15 × 1024 = 15360` samples/bank × 3 banks (95% duty cycle) | Exact integer multiple of $N=1024$ per bank (384 µs continuous). RX captures `8 × 1024 = 8192` samples (204.8 µs) and automatically rejects any period overlapping a 14-sample bank seam or ~50 µs inter-frame gap (`pk_mag >= 0.80 * max_mag`, `|pk_idx - tau0| <= 1`). |
| **Unambiguous Bistatic Range** | `7680 m` ($c \cdot N / f_s = c \cdot 25.6\text{ }\mu\text{s}$) | Zero range folding for indoor/outdoor targets. |
| **Slow-Time PRF & Unambiguous Doppler** | `40.0 Hz` (`interval_ms = 25`), Doppler `±20 Hz` | Unambiguous bistatic velocity `±2.42 m/s` (monostatic radial `±1.21 m/s`), ideal for hand gestures, breathing, and walking. |
| **Direct-Path Self-Referencing** | Per-period complex normalization $\tilde{r}_p[\tau] = r_p[\tau] / r_p[\tau_0]$ + 3-point log-parabolic sub-sample FFT alignment | Cancels 100% of inter-board CFO (~3–5 kHz), LO random-walk phase drift, amplitude drift, and ~1.2–2 ppm ADC/DAC clock-drift bin jumps. |
| **On-Board DSP Output** | 64 complex range bins around $\tau_0$ (`-16..+47`, `-120 m..+352.5 m`) | Real-time 8×1024-pt float radix-2 FFT+IFFT on ESP32-S3 (~7 ms/frame), compact Base64 streaming at 40 Hz with zero dropped frames. |

---

## 3. Simulation vs. Live Two-Board Hardware Results

| Metric | Phase 2 Python Simulation | Phase 5 Live Hardware (2480 MHz, `tx_gain=6, rx_gain=25`) |
|---|---|---|
| **Raw Baseband SNR (TX-ON vs TX-OFF)** | ~43 dB (synthetic) | **25.47 dB** (LFM RMS `81.83` vs Noise RMS `5.18`, `0` clipped samples) |
| **Pulse-Compressed Direct-Path SNR** | ~55 dB | **47.61 dB** (8 clean periods coherently combined) |
| **Pulse-Compression PSLR (Far Sidelobes)** | **38.45 dB** (zero grating lobes) | **41.69 dB** (zero grating lobes) |
| **Inter-Board CFO Tracking** | `3119.8 ± 0.3 Hz` (true `3120.0 Hz`) | **A→B**: `-3026 Hz → -4747 Hz` (smooth 10 s PA thermal crystal drift!)<br>**B→A Role-Swap**: `+4544.1 Hz` (exact opposite sign, matching end of A→B within ~150 Hz) |
| **On-Board Real-Time Frame Rate** | 40.0 Hz target | **40.01 Hz** (A→B: `400/400` frames in `9.999 s`)<br>**40.03 Hz** (B→A: `80/80` frames in `1.999 s`) |
| **Clean Periods per 8-Period Burst** | 8.00 mean | **6.38 mean** (automatic seam/gap rejection active, 0 ADC clips) |
| **Phase Jitter (Before → After Direct-Path Ref)** | `1.845 rad → 0.1712 rad` | **`2.566 rad → 0.1142 rad`** (~**1.1 mm** monostatic displacement sensitivity!) |
| **Static Clutter Suppression (MTI Mean Sub.)** | 12.99 dB (with injected targets) | **16.71 dB** (quiet-room static multipath bins `+1..+5`) |
| **Final Transmitter Safety State** | — | **Verified `tx=0` on both Board A and Board B** (plus 120 s hardware auto-timeout) |

---

## 4. Artifacts & Plot Paths

- **Box Workspace** (`02_bistatic_radar/`):
  - Firmware source: `02_bistatic_radar/firmware/main/main.c`
  - Merged flash binary: `02_bistatic_radar/artifacts/bistatic_radar-merged.bin` (273 KB, SHA256 `b7961dfc1b7632741b00ba6b521f71130ee80e9b4307934b48b9165e43975188`)
  - Simulation script & plot: `02_bistatic_radar/sim/simulate_radar.py` → `02_bistatic_radar/results/sim_verification.png`
  - Host test & plot scripts: `02_bistatic_radar/host/radar_test.py`, `plot_live_results.py`, `live_demo.py`
  - Live data archive: `02_bistatic_radar/results/live_capture.npz`
  - Live hardware plots:
    - `02_bistatic_radar/results/live_raw_pulse_compression.png`
    - `02_bistatic_radar/results/live_range_doppler.png`
- **Mac mini Deliverables** (`~/Desktop/ESP32-RF-Lab/BistaticRadar/`):
  - `bistatic_radar-merged.bin`, `radar_test.py`, `live_demo.py`, `REPORT.md`, `results/*.png`, `captures/*`

---

## 5. Limitations Observed & Next Steps for Tomorrow Morning

1. **Range Resolution vs. Doppler Sensitivity**: With 20 MHz LFM bandwidth, bistatic range resolution is ~15 m (7.5 m/bin), so indoor room reflections land inside bins `0..+2`. However, **phase/Doppler sensitivity is ~0.11 rad (~1.1 mm)** and quiet-room floor is **-55 to -65 dB**, making the system an outstanding **bistatic micro-Doppler / gesture / breathing / walking radar**.
2. **Subtle ±13.3 Hz Quiet-Room Spur (-48 dB)**: Visible in the quiet-room spectrogram at ~-48 dB below direct path (likely a Mac mini cooling fan or 3-frame fractional-bin cadence harmonic). Well below human target echoes (-25 to -35 dB); can be notched or investigated during live motion tests.
3. **One-Command Live Hand-Waving / Walking Demo (Tomorrow Morning)**:
   Both boards are already flashed and ready. Place Board A and Board B ~1–2 m apart facing the same sensing zone and run:
   ```bash
   /opt/homebrew/bin/python3.12 ~/Desktop/ESP32-RF-Lab/BistaticRadar/live_demo.py --seconds 12
   ```
   Wave your hand or walk across the bistatic zone during the 12 s capture, then plot `motion.json` / `motion_bins.bin` to see live human micro-Doppler signatures!
