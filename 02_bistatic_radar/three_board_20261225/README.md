# Three-Board Stationary Bistatic Link Matrix & Simultaneous Dual-RX Study (2026-12-25)

# 三板静止双基地链路矩阵与 1 发 2 收同步空房间诊断（2026-12-25）

This stationary empty-room experiment uses all three unmodified LCKFB-ESP32S3R8N8 boards (A `d8:85:ac:df:6b:d8`, B `d8:85:ac:df:68:50`, C `d8:85:ac:df:73:44`) without moving, rotating, or repositioning any board, and without a person in the room. It does **not** use Wi-Fi CSI and does **not** compute VLBI closure. All three boards ran the `bistatic_radar` 20 MHz periodic LFM firmware (40 MS/s, N=1024, PRF 40 Hz, on-board pulse compression); transmission was stopped on all boards when finished.

本次空房间静止实验使用全部三块未挪动的 LCKFB-ESP32S3R8N8 开发板（A `d8:85:ac:df:6b:d8`、B `d8:85:ac:df:68:50`、C `d8:85:ac:df:73:44`），无人进入房间，不做 Wi-Fi CSI，也不做 VLBI 闭合。三块板统一运行 `bistatic_radar` 20 MHz 周期 LFM 固件（40 MS/s、N=1024、PRF 40 Hz、板上脉冲压缩），实验结束后全部停止发射。

> **Scope & limitations / 边界声明:** Direct-path normalization in firmware divides each frame by its strongest compressed peak; it is a strongest-peak reference, not proof of geometric line of sight. This empty-room experiment does **not** claim human detection; human micro-Doppler (hand wave, walking, breathing) remains unseparated from the empty room.

![Three-board 6-link ISM response and simultaneous dual-RX slow drift](three_board_summary.svg)

## 1. Six-Link 2.4 GHz ISM Band Matrix & Reciprocity / 六链路 ISM 频段矩阵与互易性

Settings: `tx_gain=6`, `rx_gain=22`, `rx_lpf=0`, 80 frames @ 40 Hz per directed link across 5 ISM frequencies. **Zero ADC clips across all 30 link-frequency measurements.**

| Freq (MHz) | A→B peak | B→A peak | A↔B diff | A→C peak | C→A peak | A↔C diff | B→C peak | C→B peak | B↔C diff |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2402 | 93.49 | 88.65 | +0.46 dB | 57.34 | 53.78 | +0.56 dB | 7.04 | 8.77 | −1.91 dB |
| 2412 | 88.81 | 83.38 | +0.55 dB | 49.33 | 45.87 | +0.63 dB | 7.88 | 10.02 | −2.09 dB |
| 2437 | 70.73 | 68.10 | +0.33 dB | 38.74 | 37.20 | +0.35 dB | 9.98 | 11.04 | −0.88 dB |
| 2462 | 64.04 | 61.91 | +0.29 dB | 38.89 | 36.67 | +0.51 dB | 9.72 | 10.02 | −0.26 dB |
| 2480 | 56.82 | 53.72 | +0.49 dB | 33.39 | 31.00 | +0.65 dB | 9.68 | 9.68 | +0.00 dB |

Key observations:
- **Reciprocity:** `A↔B` agrees within `+0.29` to `+0.55 dB` and `A↔C` within `+0.35` to `+0.65 dB` across the entire 80 MHz ISM span, reflecting a small per-board RF chain gain offset.
- **Link-dependent frequency selectivity:** `A↔B` and `A↔C` roll off by ~4.3–4.7 dB from 2402 to 2480 MHz, whereas the weaker `B↔C` pair (~15–22 dB below `A↔B`) peaks near 2437 MHz (`9.98 / 11.04`) rather than 2402 MHz (`7.04 / 8.77`), confirming antenna-orientation and indoor multipath selectivity rather than a single uniform chip roll-off.
- **Raw baseband RMS versus compressed peak:** On `2402 MHz B→C`, raw baseband `sig_rms` was `187.03`, much higher than the compressed peak. Pulse compression still returned the listed median peak of `7.04` with zero clipping. On `2437 MHz A→C`, raw baseband `sig_rms` was `139.35`, much higher than the compressed peak, while pulse compression still returned the listed median peak of `38.74` with zero clipping. The capture does not identify the source of the elevated raw RMS.

## 2. Simultaneous 1-TX, 2-RX Stationary Captures (`A → B & C`) / 1 发 2 收同步空房间采集

Board A transmitted continuous 20 MHz LFM while Boards B and C simultaneously captured `800 frames @ 40.0 Hz` (20.0 s, safely below the 1199-frame task watchdog) with **zero clips** at two frequencies:
- `dual_2402_tx4_rx18_clean`: 2402 MHz, `tx_gain=4`, `rx_gain=18`
- `dual_2480_tx6_rx20_clean`: 2480 MHz, `tx_gain=6`, `rx_gain=20`

*(Two earlier higher-gain dual-RX runs at `2402 tx8/rx20` and `2480 tx10/rx25` clipped on the stronger `A→B` link—27 and 361,701 clips respectively—because `A→B` was ~10× stronger than during the 2026-12-23 overnight drop; only the zero-clip runs are analyzed below.)*

| Run | Link | Median peak | Peak CV | Peak dB std (P95−P05) | CFO median (std) | +1 bin phase std | +1 MTI | Far Doppler floor (|f|>5 Hz) | Strongest spur (|f|>1 Hz) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| 2402 MHz (`tx4/rx18`) | A→B | 22.44 | 2.53% | 0.220 dB (0.747 dB) | −5363.3 Hz (797.6 Hz) | **2.223°** | 18.60 dB | −50.2 dB | **−13.30 Hz (−34.0 dB)**, +13.30 Hz (−36.5 dB) |
| 2402 MHz (`tx4/rx18`) | A→C | 14.07 | 1.95% | 0.170 dB (0.503 dB) | +1007.8 Hz (342.0 Hz) | **0.672°** | 19.18 dB | −49.6 dB | +8.50 Hz (−41.6 dB); **no ±13.30 Hz spur** |
| 2480 MHz (`tx6/rx20`) | A→B | 40.18 | 3.17% | 0.276 dB (0.941 dB) | −6124.0 Hz (1077.7 Hz) | **2.724°** | 18.21 dB | −48.5 dB | **+13.30 Hz (−33.2 dB)**, −13.30 Hz (−34.2 dB) |
| 2480 MHz (`tx6/rx20`) | A→C | 24.38 | 1.73% | 0.151 dB (0.498 dB) | −138.5 Hz (361.9 Hz) | **0.431°** | 18.97 dB | −49.5 dB | −20.00 Hz (−40.4 dB); **no ±13.30 Hz spur** |

### Cross-receiver correlation (`B` vs `C` simultaneously receiving `A`) / 双接收机同步相关性

| Metric | 2402 MHz (`tx4/rx18`) | 2480 MHz (`tx6/rx20`) | Physical interpretation / 物理解释 |
|---|---:|---:|---|
| Frame-to-frame peak correlation `r_peak_raw` | +0.180 | +0.064 | Fast 25 ms fluctuations are dominated by independent receiver noise |
| **1 s smoothed peak drift `r_peak_1s_drift`** | **+0.724** | **+0.853** | **Slow (<1 Hz) peak-amplitude drift is common to both receivers, consistent with a source on the transmit side or in the shared path** |
| +1 bin phase correlation `r_phase_p1` | +0.036 | +0.060 | Phase jitter and spurs on +1 bin are receiver-pair / receiver-local |
| CFO correlation `r_cfo` | +0.083 | +0.241 | Dominated by independent crystal offsets of B and C |

### Two open questions answered by adding the third board / 三板同步回答的两个遗留问题

1. **±13.30 Hz quiet-room spur (noted since 2026-12-22):** Previously (`02_bistatic_radar/README.md`, `overnight_opt_20261223/NOTE.md`), a spur near ±13.3 Hz (≈ PRF/3 at 40 Hz) appeared on `A→B` with unknown origin. In simultaneous `A → B & C` captures, `A→B` exhibits ±13.30 Hz at −33.2 to −36.5 dB and 2.22°–2.72° +1 bin phase std (with large CFO: −5.4 to −6.1 kHz), whereas Board C simultaneously receiving the **exact same transmission from A** shows **no ±13.30 Hz spur** and **3.3×–6.3× tighter +1 bin phase stability (0.672° at 2402 MHz, 0.431° at 2480 MHz)** despite ~4 dB lower peak amplitude. Simultaneous A→B shows the spur and A→C does not. This makes a transmitter-only or room-wide cause less likely and points toward the B receive path. The cause is not proven.
2. **Slow empty-room amplitude drift (noted in `overnight_opt_20261223/NOTE.md`):** The 1-second smoothed strongest-peak amplitude correlates strongly between independent receivers B and C (`r = +0.724` at 2402 MHz, `r = +0.853` at 2480 MHz). The slow (<1 Hz) drift is common to both receivers, which is consistent with a source on the transmit side or in the shared path.

## Files in this folder
- `summary.json`: Full 6-link ISM matrix and dual-RX run metadata.
- `run_three_board_20261225.py`: Host script used on Mac mini to drive all three boards and guarantee `tx_stop` in `finally:`.
- `three_board_summary.svg`: Summary figure of the 6-link ISM matrix and simultaneous dual-RX slow drift correlation.
