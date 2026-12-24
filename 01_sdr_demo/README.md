# Two-Board Raw IQ Link

This ESP32 SDR experiment checks that two LCKFB-ESP32S3R8N8 boards can transmit and receive custom raw IQ (raw I/Q) waveforms at 2480 MHz and 40 MS/s without using the Wi-Fi packet protocol. The firmware is a local `sdr_demo` built on NoModem software-defined radio components. Measurements were taken on 2026-12-21 with tx_gain 7 and rx_gain 27.

## Results

- A→B +1 MHz tone: peak at +0.9973 MHz, CFO −2.7 kHz, NB-SNR 66.7 dB, BB-SNR 27.2 dB (`results/tone_rf_signal.png`).
- 1 Msps BPSK packets: both A→B and B→A decoded `NO-MODEM-S3-OK!`, CRC-8 passed, 0 bit errors. A→B SNR 29.5 dB, EVM 3.4%; B→A SNR 30.4 dB, EVM 3.0% (`results/bpsk_packet_rx.png`).

Later experiments in this repository build on this raw IQ path. NoModem `cell_scan` was compiled, but this repository has no record of it running on the boards or detecting an LTE cell.

![A→B tone capture at 2480 MHz](results/tone_rf_signal.png)

![1 Msps BPSK packet reception](results/bpsk_packet_rx.png)

Host scripts: `host/run_rf_tests.py`, `host/serial_run.py`. Capture metadata: `results/meta.json`.
