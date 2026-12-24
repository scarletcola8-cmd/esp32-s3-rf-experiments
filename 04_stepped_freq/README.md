# PLL Lock Range and Stepped-Frequency Ranging

This experiment maps ESP32-S3 RF PLL lock and then measures 2.4 GHz ISM stepped-frequency ranging on two LCKFB-ESP32S3R8N8 boards. The same NoModem raw IQ path used for the bistatic radar is used here. Numbers below are from `results/summary_metrics.json` and the plots. There is no separate long-form report. Measurements are from 2026-12-22.

## PLL lock (RX-only scan)

- Board A: 1840–2786 MHz continuous.
- Board B: 1847–2209 MHz and 2216–2791 MHz, with a gap at 2210–2215 MHz.
- Range usable on both boards: 2216–2786 MHz.
- RF link verified at 2275, 2355, 2380, and 2750 MHz. At 2550 MHz only board B received, twice. No RF link was verified below 2210 MHz.

![PLL lock map](results/pll_lock_map.png)

## ISM stepped frequency

Sweep: 2402–2482 MHz, 2 MHz steps, 41/41 tones, 82 MHz total bandwidth.

- Within-tone phase std median 1.0°. Across-tone one-way raw phase std median 61.88°, falling to 6.51° after adding the two directions (reciprocity).
- Linear fit corresponds to a one-way group delay of 3.68 ns; residual std from the line 14.91°.
- Bistatic range resolution: 14.05 m for a single 20 MHz LFM; 3.18 m for 82 MHz reciprocal stepped frequency (PSLR −11.67 dB); 5.27 m with a Hann window; 3.04 m for a stitched 82 MHz direct-path measurement.
- The lower panel of `ism_range_profile.png` is a synthetic two-target check with an injected echo, not a measured second target.

![Stepped-frequency phase calibration](results/ism_phase_calibration.png)

![Measured range profile, 20 MHz LFM vs 82 MHz stepped frequency](results/ism_range_profile.png)
