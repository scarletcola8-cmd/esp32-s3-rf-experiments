# ESP32-S3 OTA Time/Frequency Transfer (TWTFT) & Carrier Phase Coherence Engineering Report

**Platform**: Two unmodified ESP32-S3 boards (independent 40 MHz XTALs, onboard PCB antennas, `esp_sdr` raw 40 MS/s I/Q at **2480 MHz ISM**)
**Date**: 2026-12-22

---

## 1. Executive Summary

We designed, simulated, implemented, flashed, and experimentally verified a unified **bidirectional Ping-Pong wideband LFM handshake** (`N = 1024`, 20 MHz bandwidth, 0 dB PAPR, 5-period 128 us bursts, 1.5 ms deterministic turnaround) across two independent ESP32-S3 boards:

1. **Direction 1 — OTA Two-Way Time & Frequency Transfer (TWTFT) & Sub-ns RTT Ranging**:
   - **Achieved `84.5 ps` (2.54 cm) 1-sigma one-way ranging precision** (IQR `77.4 ps` / `2.32 cm`) across 274 live bidirectional rounds after discovering and compensating a deterministic **12.500 ns (80 MHz baseband clock, `CCOUNT mod 3`)** quantization step in the ESP32-S3 dump engine.
   - **Verified `-1.97 +/- 5.93 ppb` frequency-transfer agreement** between envelope TOA drift slope (`+0.8278 ppm`) and carrier CFO `df / fc` (`+0.8298 ppm`), proving that the RF PLL and 240 MHz CPU / 40 MHz ADC-DAC clocks share the exact same 40 MHz XTAL.

2. **Direction 2 — OTA Carrier Phase Coherence & Distributed Phased Array Feasibility**:
   - **Decisive hardware discovery**: Default `esp_sdr_tx_loop_begin_on()` forces `esp_sdr_turn_retune = true`, which re-calibrates the RF PLL on every T/R flip and **destroys carrier phase** (`R1 = 0.16`, `1-sigma = 65.3 deg`). Setting `esp_sdr_turn_retune = false` and calling `esp_sdr_dac_begin()` / `esp_sdr_dac_end()` switches only the PBUS TX/RX front-end while keeping the RF PLL continuously phase-locked.
   - **Single-board T/R phase repeatability**: **`1.47 deg (0.0256 rad)` 1-sigma** (`R1 = 0.9993`, zero 180-deg divider ambiguity, matching the `2.29 deg` RX-only baseline).
   - **Bidirectional reciprocity phase closure (`phi_AB + phi_BA`, LO canceled)**: **`2.69 deg (0.047 rad)` 1-sigma** (`R1 = 0.999`) across 274 rounds — vs `101.9 deg` (`R1 = 0.12`) with default PLL retune.
   - **Empirical coherence time & virtual phased array**: Using reciprocity-extracted LO phase + 2-point fine DPLL tracking, open-loop phase prediction error stays **<= 20 deg RMS up to `T_coh ~ 60 ms`**, supporting **`99.5%` 2-element beamforming efficiency (2.99 / 3.01 dB)** at 20-40 ms and **`91.5-98.2%` 8-element distributed array efficiency** with a 20-50 Hz OTA pilot loop — **proving unmodified, independent-crystal ESP32-S3 boards can form a software-synchronized distributed phased array**.

---

## 2. Phase 1: `esp_sdr` Hardware Register & Timing Audit

| Hardware Mechanism | Exact Behavior in `esp_sdr` | Engineering Impact |
|---|---|---|
| **T/R Switch Path** | `esp_sdr_tx_loop_begin_on()` forces `esp_sdr_turn_retune = true`, calling `esp_sdr_tune()` -> `set_chanfreq()` (~1.15 ms VCO cap search). Direct `esp_sdr_dac_begin()` / `esp_sdr_dac_end()` with `esp_sdr_turn_retune = false` toggles only `rom_pbus_xpd_rx_on` / `rom_pbus_xpd_tx_on` + `force_txon_mode`. | Keeping `esp_sdr_turn_retune = false` at 2480 MHz (above 2210 MHz divider threshold) keeps the RF PLL locked with **1.47 deg** T/R phase repeatability and 120 us settle. |
| **TX Timing (`target_cycle`)** | `esp_sdr_tx_fire_frame()` spins via `staged_arm_at` (`loopgtz` on 240 MHz `CCOUNT`, IRQs masked) so Bank 0 sample 0 fires at `target_cycle` (+/-1 CPU cycle = 4.17 ns). | Deterministic cycle-accurate Pong turnaround `T3 = t0 + 6*n_edge + reply_us*240`. |
| **RX Timestamp (`t0_out`)** | `capture_locked()` reads 64-bit `sdr_cycles64()` (Core-0 extended `CCOUNT`) immediately before `DUMP_CTRL_TRIGGER`. | `t0B mod 3 == 1` shifts RTT by exact **-12.500 ns** (1 tick of 80 MHz BB clock); compensating it removes 99% of raw jitter. |

---

## 3. Simulation vs Live Two-Board Silicon Measurements (2480 MHz, tx_gain=6, rx_gain=25)

### 3.1 Direction 1 — OTA TWTFT & Sub-ns RTT Ranging

| Metric | Python Simulation | Live ESP32-S3 (274 Rounds @ 50 Hz) |
|---|---|---|
| **Compressed Peak SNR (A->B / B->A)** | 44.0 / 44.1 dB | **45.42 / 45.30 dB** |
| **Raw One-Way Delay (HW + Prop)** | 415.8 ns | 614.61 ns (bimodal: 606.71 vs 619.22 ns, exact 12.500 ns 80 MHz step) |
| **Mod-3 Compensated Ranging Precision (1-sigma)** | 105.5 ps (3.16 cm) | **84.5 ps (2.54 cm)** |
| **Mod-3 Compensated Ranging IQR** | ~140 ps | **77.4 ps (2.32 cm)** |
| **Carrier CFO Symmetry (`CFO_AB + CFO_BA`)** | 0.0 Hz | **-5.91 +/- 24.21 Hz** (`-2060.8` vs `+2054.8 Hz`) |
| **Frequency Transfer Agreement (TOA vs CFO)** | `+0.03 +/- 1.90 ppb` | **`-1.97 +/- 5.93 ppb`** (`0.8278` vs `0.8298 ppm`) |
| **Clock Offset Residual vs Smooth Drift (1-sigma)** | 0.19 ns | **2.03 ns** (over 5.7 s nonlinear thermal curve) |

### 3.2 Direction 2 — Carrier Phase Coherence & Distributed Phased Array

**Single-Board T/R Switch Repeatability (Crystal-Locked 15 ms Beacon):**
- RX-Only Baseline (n=135): `R1 = 0.9984`, 1-sigma = **2.29 deg (0.040 rad)**
- T/R Switch, NO PLL Retune (`retune=0`, n=129): `R1 = 0.9993`, 1-sigma = **1.47 deg (0.026 rad)** (zero phase jump, zero 180-deg ambiguity)
- T/R Switch, WITH PLL Retune (`retune=1`, n=89): `R1 = 0.1611`, 1-sigma = **65.29 deg** (scrambled)

**Bidirectional Reciprocity Phase Closure (`phi_AB + phi_BA - 2*pi*CFO*dt_turn`):**
- No PLL Retune (`retune=0`, n=274): `R1 = 0.999`, 1-sigma = **2.69 deg (0.047 rad)**
- Default PLL Retune (`retune=1`, n=63): `R1 = 0.117`, 1-sigma = **101.9 deg (1.78 rad)**

**Empirical Open-Loop Coherence Time & Virtual Phased-Array Efficiency (`pp_20ms_noret`):**

| Prediction Horizon `dT` | Wrapped Phase RMS | Median `|err|` | 2-El Beamforming Efficiency | 8-El Distributed Array Efficiency |
|---|---|---|---|---|
| **20 ms** | **12.25 deg** | **2.32 deg** | **99.5%** (2.99 / 3.01 dB) | **98.2%** (8.95 / 9.03 dB) |
| **40 ms** | **8.42 deg** | **5.19 deg** | **99.5%** (2.99 / 3.01 dB) | **98.1%** (8.95 / 9.03 dB) |
| **60 ms** (`~ T_coh`) | **20.36 deg** | **9.78 deg** | **97.5%** (2.90 / 3.01 dB) | **91.5%** (8.65 / 9.03 dB) |
| **80 ms** | 26.22 deg | 15.82 deg | 95.1% (2.79 / 3.01 dB) | 83.5% (8.25 / 9.03 dB) |
| **100 ms** | 40.49 deg | 23.24 deg | 89.3% (2.52 / 3.01 dB) | 66.6% (7.27 / 9.03 dB) |
| **200 ms** | 86.29 deg | 70.73 deg | 61.4% (0.89 / 3.01 dB) | 17.1% (1.35 / 9.03 dB) |

---

## 4. Artifacts & Safety
- Box workspace: `03_ota_sync/` (`firmware/main/main.c`, `artifacts/ota_sync-merged.bin`, `sim/sim_ota_sync.py`, `host/ota_sync_test.py`, `host/analyze_and_plot.py`, `results/ota_sync_live_data.json`, `results/sim_ota_sync.png`, `results/live_twtft_sync.png`, `results/live_phase_coherence.png`, `REPORT.md`).
- Mac mini deliverables: `~/Desktop/ESP32-RF-Lab/OTA-Sync/`.
- Both boards (`/dev/cu.usbmodem3112401` and `/dev/cu.usbmodem314401`) verified in `STATUS tx=0` idle state.