#!/usr/bin/env python3
"""
Phase 2 Simulation: ESP32-S3 OTA Two-Way Time & Frequency Transfer (TWTFT)
and Reciprocity Carrier Phase Coherence / Distributed Phased Array Feasibility.
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

np.random.seed(42)

# Physical & Hardware Parameters (matching ESP32-S3 esp_sdr at 2480 MHz)
FC = 2480e6            # Hz
FS = 40e6              # 40 MS/s
F_CPU = 240e6          # 240 MHz CCOUNT (6 cycles/sample)
N_LFM = 1024           # 25.6 us per LFM period
BW = 20e6              # 20 MHz LFM bandwidth
K_TX = 5               # 5 periods in TX burst (128 us)
N_CAP = 15360          # 384 us RX capture window
RAW_SNR_DB = 25.0      # Matches live ESP32-S3 2480 MHz measurement
N_ROUNDS = 250
T_PERIOD = 0.020       # 20 ms (50 Hz Ping-Pong rate)
T_REPLY = 0.0035       # 3.5 ms deterministic turnaround
TAU_PROP_TRUE = 3.3356e-9   # 1.000 m propagation delay
TAU_HW_TRUE = 412.5e-9      # Constant TX+RX hardware pipeline delay
C0 = 299792458.0

# Generate unit 20 MHz periodic LFM + Hamming-tapered matched filter (DC notched)
n = np.arange(N_LFM, dtype=np.float64)
phi_lfm = np.pi * (BW / FS) * ((n * n) / N_LFM - n)
lfm_1 = np.exp(1j * phi_lfm)
LFM_FFT = np.fft.fft(lfm_1)
freqs = np.fft.fftfreq(N_LFM, d=1.0 / FS)
win = np.where((np.arange(N_LFM) != 0) & (np.abs(freqs) <= BW / 2),
               0.54 + 0.46 * np.cos(np.pi * freqs / (BW / 2)), 0.0)
MF_CONJ = np.conj(LFM_FFT) * win / N_LFM

# Build 5-period TX burst
tx_burst = np.tile(lfm_1, K_TX)

def frac_delay_burst(sig, delay_samples, cfo_hz, phi0, snr_db):
    """Place tx_burst into N_CAP RX capture with exact fractional sample delay, CFO, phase, and AWGN."""
    int_d = int(np.floor(delay_samples))
    frac_d = delay_samples - int_d
    # Apply exact fractional delay in frequency domain to padded burst
    L = len(sig) + 64
    S = np.fft.fft(sig, n=L)
    f_norm = np.fft.fftfreq(L)
    sig_frac = np.fft.ifft(S * np.exp(-1j * 2 * np.pi * f_norm * frac_d))[:len(sig) + 16]

    rx = np.zeros(N_CAP, dtype=np.complex128)
    end = min(N_CAP, int_d + len(sig_frac))
    rx[int_d:end] = sig_frac[:end - int_d]

    # Apply CFO and carrier phase referenced to exact burst start sample delay_samples
    t_rel = (np.arange(N_CAP) - delay_samples) / FS
    rx *= np.exp(1j * (phi0 + 2 * np.pi * cfo_hz * t_rel))

    # AWGN
    sig_pow = 1.0
    noise_std = np.sqrt(sig_pow / (10.0 ** (snr_db / 10.0)) / 2.0)
    rx += noise_std * (np.random.randn(N_CAP) + 1j * np.random.randn(N_CAP))
    return rx

def demod_burst(rx):
    """Exact same algorithm we will implement in ESP32-S3 firmware:
    1) Coarse rising-edge energy detector (64-sample blocks)
    2) 3 interior 1024-sample periods FFT matched filter
    3) 3-pt log-parabolic sub-sample TOA + unambiguous unwrap via coarse edge
    4) Intra-burst CFO and carrier phase referenced to TX sample 0 (n_true)
    """
    # 1. Coarse energy profile in 64-sample blocks
    blk = 64
    n_blk = N_CAP // blk
    pwr = np.mean(np.abs(rx[:n_blk * blk].reshape(n_blk, blk)) ** 2, axis=1)
    p_max = np.max(pwr)
    p_med = np.median(pwr)
    thresh = p_med + 0.25 * (p_max - p_med)
    above = np.where(pwr > thresh)[0]
    n_edge = int(above[0] * blk) if len(above) > 0 else 0

    # 2. Pick 3 interior periods starting 512 samples past coarse edge
    n_win = min(max(n_edge + 512, 0), N_CAP - 3 * N_LFM)
    z_peaks = np.zeros(3, dtype=np.complex128)
    taus = np.zeros(3)
    snrs = np.zeros(3)

    for p in range(3):
        seg = rx[n_win + p * N_LFM : n_win + (p + 1) * N_LFM]
        prof = np.fft.ifft(np.fft.fft(seg) * MF_CONJ)
        mag = np.abs(prof)
        k_pk = int(np.argmax(mag))
        ym = np.log(mag[(k_pk - 1) % N_LFM] + 1e-12)
        y0 = np.log(mag[k_pk] + 1e-12)
        yp = np.log(mag[(k_pk + 1) % N_LFM] + 1e-12)
        denom = (ym - 2 * y0 + yp)
        delta = 0.5 * (ym - yp) / denom if abs(denom) > 1e-12 else 0.0
        delta = np.clip(delta, -0.5, 0.5)
        taus[p] = (k_pk + delta) % N_LFM
        z_peaks[p] = prof[k_pk]
        # Noise floor away from peak
        mask = np.ones(N_LFM, dtype=bool)
        for d in range(-16, 17):
            mask[(k_pk + d) % N_LFM] = False
        noise_rms = np.sqrt(np.mean(mag[mask] ** 2))
        snrs[p] = 20 * np.log10(mag[k_pk] / (noise_rms + 1e-12))

    # Circular mean of taus
    ang_tau = np.angle(np.mean(np.exp(1j * 2 * np.pi * taus / N_LFM)))
    tau_mean = (ang_tau / (2 * np.pi) * N_LFM) % N_LFM

    # Unwrap n_true closest to n_edge
    # Candidate: n_cand = n_win + tau_mean - m * N_LFM
    m_est = int(np.round((n_win + tau_mean - n_edge) / N_LFM))
    n_true = n_win + tau_mean - m_est * N_LFM

    # Intra-burst CFO from phase step across periods
    T_sym = N_LFM / FS
    dphi = np.angle(np.sum(z_peaks[1:] * np.conj(z_peaks[:-1])))
    cfo_est = dphi / (2 * np.pi * T_sym)

    # De-rotate z_peaks[p] back to TX period 0 (which is m_est periods before p=0)
    # Period p has TX sample 0 at n_win + p*N_LFM + tau_mean = n_true + (m_est + p)*N_LFM
    z_derot = [z_peaks[p] * np.exp(-1j * dphi * (m_est + p)) for p in range(3)]
    phi0_est = np.angle(np.mean(z_derot))

    return n_true, phi0_est, cfo_est, float(np.mean(snrs))

# Simulate 250 Ping-Pong rounds with realistic ESP32-S3 crystal skew + thermal drift + PLL phase noise
# True clock of Board B relative to Board A: t_B(t) = t0_offset + int (1 + eps(t)) dt
eps0 = 1.8e-6          # +1.8 ppm -> +4464 Hz CFO at 2480 MHz
eps_slope = -60e-9     # -60 ppb/s thermal drift (~ -149 Hz/s)
t_offset0 = 0.012345   # arbitrary initial clock offset (12.345 ms)

# Shared XTAL drives both CPU/ADC/DAC and RF PLL!
t_rounds = np.arange(N_ROUNDS) * T_PERIOD
# Integrate phase noise random walk for inter-board LO phase (realistic 0.05 rad/sqrt(20ms) + 0.03 rad white)
pn_rw = np.cumsum(0.035 * np.random.randn(N_ROUNDS))
pn_white_ab = 0.03 * np.random.randn(N_ROUNDS)
pn_white_ba = 0.03 * np.random.randn(N_ROUNDS)
theta_hw_ab = 0.72     # constant TX_A - RX_B RF chain phase
theta_hw_ba = -1.15    # constant TX_B - RX_A RF chain phase
phi_ch = -2 * np.pi * FC * TAU_PROP_TRUE

# Storage
T1_arr, R2_arr, T3_arr, R4_arr = [], [], [], []
phi_ab_arr, phi_ba_arr, cfo_ab_arr, cfo_ba_arr = [], [], [], []
snr_ab_arr, snr_ba_arr = [], []

def t_B_of_tA(tA):
    return t_offset0 + tA + eps0 * tA + 0.5 * eps_slope * tA * tA

def t_A_of_tB(tB):
    # Newton inversion (exact to < 1e-18 s)
    tA = tB - t_offset0
    for _ in range(3):
        f = t_B_of_tA(tA) - tB
        df = 1.0 + eps0 + eps_slope * tA
        tA -= f / df
    return tA

def lo_phase_diff(tA, idx):
    # Phi_A(t) - Phi_B(t) = -2*pi*FC*(eps0*t + 0.5*eps_slope*t^2) + pn_rw
    return -2 * np.pi * FC * (eps0 * tA + 0.5 * eps_slope * tA * tA) + pn_rw[idx]

for i in range(N_ROUNDS):
    t1_A = t_rounds[i]
    T1 = t1_A * F_CPU

    # A -> B arrival in B's clock
    t2_A = t1_A + TAU_PROP_TRUE + TAU_HW_TRUE
    t2_B = t_B_of_tA(t2_A)

    # Board B RX window starts ~100 us before arrival (with realistic 5 us jitter)
    t0_B = t2_B - (100e-6 + np.random.uniform(-5e-6, 5e-6))
    t0_B_cyc = np.round(t0_B * F_CPU)
    t0_B = t0_B_cyc / F_CPU
    delay_B_samp = (t2_B - t0_B) * FS

    eps_now = eps0 + eps_slope * t1_A
    cfo_ab_true = -FC * eps_now
    phi_ab_true = phi_ch + lo_phase_diff(t1_A, i) + theta_hw_ab + pn_white_ab[i]

    rx_B = frac_delay_burst(tx_burst, delay_B_samp, cfo_ab_true, phi_ab_true, RAW_SNR_DB)
    n_true_B, phi_ab_hat, cfo_ab_hat, snr_ab = demod_burst(rx_B)
    R2 = t0_B_cyc + 6.0 * n_true_B

    # Board B schedules reply at exact integer CCOUNT T3 = round(R2) + T_REPLY * F_CPU
    T3 = np.round(R2) + int(round(T_REPLY * F_CPU))
    t3_B = T3 / F_CPU
    t3_A = t_A_of_tB(t3_B)

    # B -> A arrival in A's clock
    t4_A = t3_A + TAU_PROP_TRUE + TAU_HW_TRUE
    t0_A = t4_A - (100e-6 + np.random.uniform(-5e-6, 5e-6))
    t0_A_cyc = np.round(t0_A * F_CPU)
    t0_A = t0_A_cyc / F_CPU
    delay_A_samp = (t4_A - t0_A) * FS

    cfo_ba_true = +FC * eps_now
    phi_ba_true = phi_ch - lo_phase_diff(t3_A, i) + theta_hw_ba + pn_white_ba[i]

    rx_A = frac_delay_burst(tx_burst, delay_A_samp, cfo_ba_true, phi_ba_true, RAW_SNR_DB)
    n_true_A, phi_ba_hat, cfo_ba_hat, snr_ba = demod_burst(rx_A)
    R4 = t0_A_cyc + 6.0 * n_true_A

    T1_arr.append(T1); R2_arr.append(R2); T3_arr.append(T3); R4_arr.append(R4)
    phi_ab_arr.append(phi_ab_hat); phi_ba_arr.append(phi_ba_hat)
    cfo_ab_arr.append(cfo_ab_hat); cfo_ba_arr.append(cfo_ba_hat)
    snr_ab_arr.append(snr_ab); snr_ba_arr.append(snr_ba)

T1 = np.array(T1_arr); R2 = np.array(R2_arr); T3 = np.array(T3_arr); R4 = np.array(R4_arr)
phi_ab = np.array(phi_ab_arr); phi_ba = np.array(phi_ba_arr)
cfo_ab = np.array(cfo_ab_arr); cfo_ba = np.array(cfo_ba_arr)

# === Direction 1: TWTFT Analysis ===
# Carrier-derived skew eps_cfo = (cfo_ba - cfo_ab) / (2 * FC)
eps_cfo = (cfo_ba - cfo_ab) / (2.0 * FC)
# Skew-compensated one-way delay (prop + hw):
# (R4 - T1) = (T3 - R2) / (1 + eps) + 2*(tau_prop + tau_hw)*F_CPU
tau_ow_ns = 0.5 * ((R4 - T1) - (T3 - R2) / (1.0 + eps_cfo)) / F_CPU * 1e9
tau_true_ns = (TAU_PROP_TRUE + TAU_HW_TRUE) * 1e9
rtt_err_ns = tau_ow_ns - tau_true_ns

# Inter-board clock offset Delta_t = 0.5 * ((R2 - T1) + (T3 - R4)) / F_CPU
dt_meas = 0.5 * ((R2 - T1) + (T3 - R4)) / F_CPU
dt_true = np.array([t_B_of_tA(t) - t for t in t_rounds])
dt_err_ns = (dt_meas - dt_true) * 1e9

# Compare TOA-derived skew d(Delta_t)/dt vs CFO-derived skew eps_cfo
p_dt = np.polyfit(t_rounds, dt_meas, 2)
eps_toa = 2 * p_dt[0] * t_rounds + p_dt[1]
skew_diff_ppb = (eps_toa - eps_cfo) * 1e9

# === Direction 2: Reciprocity Carrier Phase Analysis ===
# Sum cancels LO phase offset once CFO over turnaround (T3 - R2)/F_CPU is compensated
dt_turn = (T3 - R2) / F_CPU
cfo_sym = 0.5 * (cfo_ba - cfo_ab)  # = f_B - f_A
# phi_ab + phi_ba = 2*phi_ch + const + (Phi_A(t1)-Phi_B(t1)) - (Phi_A(t3)-Phi_B(t3))
# Since d/dt(Phi_A - Phi_B) = -2*pi*cfo_sym, (Phi_A(t1)-Phi_B(t1)) - (Phi_A(t3)-Phi_B(t3)) = +2*pi*cfo_sym*(t3-t1)
phi_sum_corr = np.angle(np.exp(1j * (phi_ab + phi_ba - 2 * np.pi * cfo_sym * dt_turn)))
phi_sum_centered = np.angle(np.exp(1j * (phi_sum_corr - np.angle(np.mean(np.exp(1j * phi_sum_corr))))))

# Difference isolates LO phase offset: 0.5*(phi_ab - phi_ba) (unwrapped using known CFO)
# Step-to-step LO phase prediction error at horizons dK = 1, 2, 3, 5, 10 rounds (20..200 ms)
dphi_lo_meas = np.unwrap(phi_ab - phi_ba) * 0.5
# Wait: unwrap with CFO guidance!
dphi_raw = 0.5 * np.angle(np.exp(1j * (phi_ab - phi_ba)))  # wrapped in [-pi/2, pi/2] -> use 2x then /2
phi_diff_2x = np.angle(np.exp(1j * (phi_ab - phi_ba)))
# Guided unwrap of 2*DeltaPhi_LO using -4*pi*cfo_sym*T_PERIOD
lo2_unw = np.zeros(N_ROUNDS)
lo2_unw[0] = phi_diff_2x[0]
for i in range(1, N_ROUNDS):
    pred = lo2_unw[i - 1] - 4 * np.pi * (0.5 * (cfo_sym[i - 1] + cfo_sym[i])) * T_PERIOD
    resid = np.angle(np.exp(1j * (phi_diff_2x[i] - pred)))
    lo2_unw[i] = pred + resid
lo_unw = 0.5 * lo2_unw

horizons = [1, 2, 3, 5, 10]
pred_rms_rad = []
bf_eff = []
for dk in horizons:
    errs = []
    for i in range(N_ROUNDS - dk):
        # Predict LO phase dk rounds ahead using current LO phase + current CFO
        pred_lo = lo_unw[i] - 2 * np.pi * cfo_sym[i] * (dk * T_PERIOD)
        err = np.angle(np.exp(1j * (lo_unw[i + dk] - pred_lo)))
        errs.append(err)
    errs = np.array(errs)
    rms = np.sqrt(np.mean(errs ** 2))
    pred_rms_rad.append(rms)
    # 2-element beamforming efficiency: E[|1 + exp(j*err)|^2] / 4 = (1 + E[cos(err)]) / 2
    bf_eff.append(0.5 * (1.0 + np.mean(np.cos(errs))))

print("=== SIMULATION RESULTS ===")
print(f"Compressed SNR: A->B {np.mean(snr_ab_arr):.2f} dB, B->A {np.mean(snr_ba_arr):.2f} dB")
print(f"One-way delay (RTT/2) bias: {np.mean(rtt_err_ns):.4f} ns, 1-sigma jitter: {np.std(rtt_err_ns):.4f} ns ({np.std(rtt_err_ns)*0.3*100:.2f} cm)")
print(f"Clock offset sync error 1-sigma: {np.std(dt_err_ns):.4f} ns")
print(f"TOA-slope vs Carrier-CFO skew agreement: mean {np.mean(skew_diff_ppb):.2f} ppb, std {np.std(skew_diff_ppb):.2f} ppb")
print(f"Reciprocity phase-sum std (LO canceled): {np.std(phi_sum_centered):.4f} rad ({np.degrees(np.std(phi_sum_centered)):.2f} deg)")
for dk, rms, eff in zip(horizons, pred_rms_rad, bf_eff):
    print(f"  Horizon {dk*T_PERIOD*1000:4.0f} ms: phase pred RMS = {rms:.3f} rad ({np.degrees(rms):.1f} deg), 2-el BF eff = {eff*100:.1f}% ({10*np.log10(2*eff):.2f} / 3.01 dB)")

# Plot 2x2 summary
fig, axs = plt.subplots(2, 2, figsize=(12, 8.5), dpi=140)
fig.suptitle("ESP32-S3 OTA TWTFT & Reciprocity Phase Coherence Simulation (2480 MHz, 20 MHz LFM, 25 dB SNR)", fontsize=12, fontweight="bold")

ax = axs[0, 0]
ax.hist(rtt_err_ns, bins=30, color="#2563eb", alpha=0.8, edgecolor="white")
ax.axvline(0, color="#dc2626", ls="--", lw=1.2)
ax.set_title(f"One-Way Delay Error (1σ = {np.std(rtt_err_ns):.3f} ns / {np.std(rtt_err_ns)*30:.1f} cm)")
ax.set_xlabel("Delay Error (ns)")
ax.set_ylabel("Count")
ax.grid(alpha=0.25)

ax = axs[0, 1]
ax.plot(t_rounds, eps_cfo * 1e6, "o", ms=2.5, alpha=0.6, color="#059669", label="Carrier CFO / f_c (ppm)")
ax.plot(t_rounds, eps_toa * 1e6, "-", lw=2.2, color="#dc2626", label="TOA Drift Slope d(Δt)/dt (ppm)")
ax.set_title(f"Frequency Transfer: CFO vs TOA Skew (diff {np.std(skew_diff_ppb):.1f} ppb)")
ax.set_xlabel("Time (s)")
ax.set_ylabel("Clock Skew (ppm)")
ax.legend(fontsize=8.5)
ax.grid(alpha=0.25)

ax = axs[1, 0]
ax.plot(t_rounds, np.degrees(phi_sum_centered), ".", ms=3.5, color="#7c3aed")
ax.axhline(0, color="gray", ls="--", lw=1)
ax.set_title(f"Reciprocity Phase Sum φ_AB + φ_BA (LO Canceled, 1σ = {np.degrees(np.std(phi_sum_centered)):.2f}°)")
ax.set_xlabel("Time (s)")
ax.set_ylabel("Residual Phase Sum (deg)")
ax.set_ylim(-30, 30)
ax.grid(alpha=0.25)

ax = axs[1, 1]
hor_ms = [dk * T_PERIOD * 1000 for dk in horizons]
ax.plot(hor_ms, np.degrees(pred_rms_rad), "o-", lw=2, color="#ea580c", label="LO Phase Pred RMS (deg)")
ax.axhline(20, color="#dc2626", ls="--", lw=1.2, label="20° Beamforming Threshold")
ax2 = ax.twinx()
ax2.plot(hor_ms, [e * 100 for e in bf_eff], "s--", lw=1.8, color="#0284c7", label="2-El Array Efficiency (%)")
ax2.set_ylabel("Array Efficiency (%)", color="#0284c7")
ax2.set_ylim(50, 102)
ax.set_title("Phase Prediction Error & Virtual Phased-Array Efficiency")
ax.set_xlabel("Prediction Horizon ΔT (ms)")
ax.set_ylabel("Phase Error RMS (deg)", color="#ea580c")
ax.grid(alpha=0.25)
lines1, labels1 = ax.get_legend_handles_labels()
lines2, labels2 = ax2.get_legend_handles_labels()
ax.legend(lines1 + lines2, labels1 + labels2, fontsize=8, loc="lower left")

plt.tight_layout()
plt.savefig(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "sim_ota_sync.png"))
print("Saved", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "sim_ota_sync.png"))
