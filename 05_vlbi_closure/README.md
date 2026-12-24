# Three-Board VLBI-Style Closure

Three LCKFB-ESP32S3R8N8 boards take turns transmitting while the other two receive at 2480 MHz with 20 MHz LFM (tx_gain 8, `tr_retune = 0`). This is a VLBI-style closure test on ESP32-S3 raw IQ captures, not an astronomical VLBI observation. Measurements are from 2026-12-22. There is no separate long-form report. The values below are those computed by `host/make_plots.py` for `results/plots/fig3_closure_summary.png`, after dropping points more than 4 ns from the median.

| Trial | Closure delay (ideal 0) | Closure phase (ideal 0) |
|---|---|---|
| Trial 1 | +19.70 ± 0.60 ns | — |
| Trial 2 | +2.79 ± 0.56 ns | −26.3 ± 3.5° |
| Trial 3 | −1.38 ± 0.45 ns | −22.4 ± 4.1° |
| Trial 2 direct raw IQ cross-correlation | +2.75 ns | −29.3° |

Trial 2 raw IQ cross-correlation peaks: BC 0.9498, CA 0.9775, AB 0.9264.

Closure delay and closure phase did not go to zero. Trial 2 and Trial 3 closure delays have opposite signs; the cause was not identified. `host/analyze_vlbi_closure.py` does not apply the outlier rejection above, so its closure numbers differ; the plots and `make_plots.py` are the reference used here.

![Trial 2 raw IQ cross-correlation](results/plots/fig1_vlbi_raw_xcorr.png)

![Trial 2 baseline delay and CFO tracking](results/plots/fig2_baseline_tracking.png)

![Closure delay and closure phase](results/plots/fig3_closure_summary.png)
