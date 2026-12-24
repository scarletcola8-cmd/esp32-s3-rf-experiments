# Two-Board Bistatic LFM Radar

This is the ESP32-S3 radar experiment in the repository: two LCKFB-ESP32S3R8N8 boards run a 20 MHz periodic LFM radar as a bistatic radar at 2480 MHz and 40 MS/s (N=1024, PRF 40 Hz). The boards capture raw IQ through NoModem and run as a software-defined radio pair. Pulse compression is done on the board; each frame returns 64 range bins. The boards have independent crystals. Coherence is recovered in software by per-period complex normalization to the strongest compressed peak (the direct-path reference) plus sub-bin alignment. The live capture below used tx_gain 6 and rx_gain 25 on 2026-12-22.

## Live results

| Metric | Result |
|---|---|
| Raw baseband SNR | 25.47 dB |
| Pulse-compressed direct-path SNR | 47.61 dB |
| Pulse compression PSLR | 41.69 dB (simulation 38.45 dB) |
| Frame rate | 40.01 Hz (400/400 frames) |
| Phase jitter, before → after direct-path reference | 2.566 → 0.1142 rad |
| MTI static-clutter suppression | 16.71 dB |

Bistatic range resolution at 20 MHz is about 15 m. A quiet-room spur near ±13.3 Hz, about −48 dB, was present; its source was not identified. See [REPORT.md](REPORT.md).

![Live raw IQ and pulse compression](results/live_raw_pulse_compression.png)

![Live range-Doppler capture](results/live_range_doppler.png)

## Follow-on work

- Offline direct-path cancellation on stored static-room data is in `direct_cancel/`. Those residuals are not a target detection.
- A 30 s empty-room baseline is in `quiet_baseline_20261222/`.
- Human micro-Doppler (hand wave, walking, breathing) could not be separated from the empty room (`exp2_human_doppler_20261222/`).
- Overnight checks of a weaker 2480 MHz direct path are in `overnight_opt_20261223/`. The cause of the drop was not determined.
- A three-board stationary 6-link ISM sweep and simultaneous 1-TX / 2-RX empty-room study (2026-12-25) is in [`three_board_20261225/README.md`](three_board_20261225/README.md). Simultaneous `A → B & C` captures show ±13.30 Hz on A→B and not on A→C (C achieved 0.431° +1 bin phase std at 2480 MHz); this makes a transmitter-only or room-wide cause less likely and points toward the B receive path. The 1 s slow peak-amplitude correlation is `r = +0.724` at 2402 MHz and `r = +0.853` at 2480 MHz; that slow drift is common to both receivers, which is consistent with a source on the transmit side or in the shared path.
