# Over-the-Air Two-Way Time and Frequency Transfer

Two LCKFB-ESP32S3R8N8 boards exchange a bidirectional ping-pong LFM handshake at 2480 MHz (N=1024, 20 MHz, 1.5 ms turnaround) over 274 rounds. The firmware uses NoModem raw IQ capture on the ESP32-S3 Wi-Fi radio. The boards have independent crystals. Measurements are from 2026-12-22. See [REPORT.md](REPORT.md).

## Results

- Receive timestamps contain a fixed 12.500 ns quantization step from the 80 MHz baseband clock. After compensation, one-way ranging 1σ = 84.5 ps (2.54 cm), IQR 77.4 ps.
- Frequency transfer: envelope TOA drift slope +0.8278 ppm, carrier CFO +0.8298 ppm, difference −1.97 ± 5.93 ppb.
- Default TX/RX switching retunes the PLL and scrambles carrier phase. With `esp_sdr_turn_retune = false`, single-board TX/RX phase repeatability was 1.47° (65.29° with retune), and bidirectional reciprocal phase closure was 2.69° (101.9° with default retune).
- Open-loop phase prediction, computed from prediction error rather than a built array: 99.5% two-element beamforming efficiency at 20–40 ms; 91.5% eight-element efficiency at 60 ms; 17.1% at 200 ms. A multi-board array was not assembled.

![Live two-way time and frequency transfer](results/live_twtft_sync.png)

![Live carrier-phase coherence](results/live_phase_coherence.png)
