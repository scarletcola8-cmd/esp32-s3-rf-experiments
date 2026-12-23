#!/usr/bin/env python3
"""
Phase 2: ESP32-S3 Non-Coherent Bistatic Radar DSP Simulation (v2)
Models two non-coherent ESP32-S3 boards at 2480 MHz, 40 MS/s, 10-bit ADC/DAC:
- Constant-envelope Band-Limited LFM Chirp (N=1024, B=20 MHz, -10..+10 MHz, 0 dB PAPR)
  -> 100% inside ESP32-S3 analog baseband LPF passband, zero grating lobes!
- 3.12 kHz inter-board CFO + random-walk LO phase drift + 1.25 ppm ADC/DAC clock drift
- 4th-order analog baseband LPF (12 MHz single-sided = 24 MHz RF BW) + DC offset
- 14-sample TX bank seam rejection
- Direct-path self-referencing + sub-sample fractional-delay alignment (kills integer-bin jumps!)
- Direct path (0 dB) + static wall clutter (-18 dB at +2 bins)
  + moving human/hand target 1 (-35 dB at +4 bins, oscillating micro-Doppler)
  + moving target 2 (-38 dB at +10 bins, constant -8.5 Hz Doppler)
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import signal

# --- System Parameters ---
FS = 40e6                # 40 MS/s
FC = 2480e6              # 2480 MHz ISM
C = 299792458.0
LAM = C / FC             # ~0.12088 m
N = 1024                 # Period length (25.6 us -> 7680 m unambiguous bistatic range)
BW = 20e6                # 20 MHz chirp bandwidth (-10 MHz .. +10 MHz)
K_PERIODS = 8            # Periods per RX burst (8192 samples = 204.8 us)
PRF = 40.0               # 40 Hz slow-time frame rate (25 ms interval)
N_FRAMES = 256           # 6.4 seconds slow-time observation
TX_AMP = 380.0           # DAC amplitude (10-bit signed -512..511)

rng = np.random.default_rng(42)

# 1. Generate Constant-Envelope Periodic LFM Chirp (N=1024, BW=20 MHz @ 40 MS/s)
# Instantaneous frequency sweeps linearly from -BW/2 to +BW/2 over N samples:
#   phi[n] = pi * (BW / FS) * (n^2 / N - n)  (periodic phase at n=0 and n=N: phi[0]=0, phi[N]=0 mod 2pi since BW*N/FS = 512 is even!)
n_idx = np.arange(N, dtype=np.float64)
phi_chirp = np.pi * (BW / FS) * ((n_idx ** 2) / N - n_idx)
tx_unit = np.exp(1j * phi_chirp)
tx_qtz = np.round(TX_AMP * tx_unit.real) + 1j * np.round(TX_AMP * tx_unit.imag)

# Matched filter reference in frequency domain (Hann-tapered across passband for ultra-low sidelobes, DC notched)
TX_FFT = np.fft.fft(tx_unit)
freqs = np.fft.fftfreq(N, d=1.0 / FS)
pass_mask = np.abs(freqs) <= (BW / 2.0)
win_f = np.zeros(N, dtype=np.float64)
# Raised-cosine / Hann taper across [-BW/2, +BW/2]
win_f[pass_mask] = 0.54 + 0.46 * np.cos(np.pi * freqs[pass_mask] / (BW / 2.0))
win_f[0] = 0.0  # notch DC / LO leakage
MF_CONJ = np.conj(TX_FFT) * win_f

# Analog baseband LPF (12 MHz single-sided = 24 MHz two-sided, 4th-order Butterworth)
sos_lpf = signal.butter(4, 12e6 / (FS / 2), btype="low", output="sos")

def fractional_shift(vec, delta):
    """Circularly shift complex array vec by -delta samples using FFT phase ramp."""
    L = len(vec)
    k = np.fft.fftfreq(L)
    return np.fft.ifft(np.fft.fft(vec) * np.exp(1j * 2.0 * np.pi * k * delta))

def process_burst(rx_burst):
    profiles = np.zeros((K_PERIODS, N), dtype=np.complex128)
    peak_idx = np.zeros(K_PERIODS, dtype=int)
    peak_val = np.zeros(K_PERIODS, dtype=np.complex128)
    for p in range(K_PERIODS):
        seg = rx_burst[p * N : (p + 1) * N].copy()
        seg -= np.mean(seg)
        Y = np.fft.fft(seg)
        r = np.fft.ifft(Y * MF_CONJ) / N
        profiles[p] = r
        idx = int(np.argmax(np.abs(r)))
        peak_idx[p] = idx
        peak_val[p] = r[idx]

    mags = np.abs(peak_val)
    max_mag = np.max(mags)
    best_p = int(np.argmax(mags))
    tau0 = peak_idx[best_p]
    # Keep clean periods whose peak is within +-1 bin of tau0 and >= 80% of max
    clean = []
    for p in range(K_PERIODS):
        dist = min((peak_idx[p] - tau0) % N, (tau0 - peak_idx[p]) % N)
        if mags[p] >= 0.80 * max_mag and dist <= 1:
            clean.append(p)

    # Estimate CFO from consecutive clean periods at tau0
    dphis = []
    for p in range(K_PERIODS - 1):
        if p in clean and (p + 1) in clean:
            dphis.append(np.angle(profiles[p + 1, tau0] * np.conj(profiles[p, tau0])))
    cfo_est = (np.mean(dphis) / (2 * np.pi * (N / FS))) if dphis else 0.0
    raw_phase = np.angle(profiles[clean[0], tau0])

    # Coherently sum clean periods, each phase-referenced at tau0
    acc = np.zeros(N, dtype=np.complex128)
    for p in clean:
        acc += profiles[p] / profiles[p, tau0]
    acc /= len(clean)

    # Sub-sample fractional peak refinement around tau0 (3-point log-parabolic interpolation)
    m_m = np.log(np.abs(acc[(tau0 - 1) % N]) + 1e-12)
    m_0 = np.log(np.abs(acc[tau0]) + 1e-12)
    m_p = np.log(np.abs(acc[(tau0 + 1) % N]) + 1e-12)
    denom = m_m - 2.0 * m_0 + m_p
    delta = 0.5 * (m_m - m_p) / denom if abs(denom) > 1e-9 else 0.0
    delta = float(np.clip(delta, -0.5, 0.5))

    # Align entire profile to exact sub-sample peak (delta -> 0) and re-normalize at bin tau0
    acc_aligned = fractional_shift(acc, delta)
    acc_aligned /= acc_aligned[tau0]

    return acc_aligned, tau0, delta, len(clean), float(np.mean(mags[clean])), raw_phase, float(cfo_est), profiles[clean[0]]

# 2. Simulate N_FRAMES slow-time captures with realistic CFO + LO drift + 1.25 ppm clock drift
cfo_true = 3120.0        # ~3.12 kHz inter-board CFO (1.26 ppm at 2480 MHz)
t_slow = np.arange(N_FRAMES) / PRF
lo_phase_rw = np.cumsum(rng.normal(0.0, 0.35, size=N_FRAMES))

clutter_bin = 3
target_bin = 5
target2_bin = 11
amp_direct = 260.0
amp_clutter = amp_direct * 10 ** (-18.0 / 20.0)   # -18 dB static wall clutter
amp_target = amp_direct * 10 ** (-35.0 / 20.0)    # -35 dB moving target 1
amp_target2 = amp_direct * 10 ** (-38.0 / 20.0)   # -38 dB moving target 2
noise_sigma = 1.8

f_d_inst = 6.5 + 4.5 * np.sin(2 * np.pi * 0.30 * t_slow)
phi_target = 2 * np.pi * np.cumsum(f_d_inst) / PRF
phi_target2 = 2 * np.pi * (-8.5) * t_slow

R_PRE = 16
R_POST = 48
N_RBINS = R_PRE + R_POST

R_mat_ref = np.zeros((N_FRAMES, N_RBINS), dtype=np.complex128)
ref_clutter_phases = np.zeros(N_FRAMES)
unref_clutter_phases = np.zeros(N_FRAMES)
cfo_ests = np.zeros(N_FRAMES)
clean_counts = np.zeros(N_FRAMES, dtype=int)
example_profile = None
example_tau0 = 0

tx_burst_base = np.tile(tx_qtz, K_PERIODS + 2)

for m in range(N_FRAMES):
    # Asynchronous trigger + 1.26 ppm clock drift (drifting fractional sample delay!)
    drift_samples = (cfo_true / FC) * FS * t_slow[m]
    start_off = int((137 + np.floor(drift_samples)) % N)
    frac_off = drift_samples - np.floor(drift_samples)
    tx_seg = tx_burst_base[start_off : start_off + K_PERIODS * N].copy()
    tx_seg = fractional_shift(tx_seg, -frac_off)

    # Inject a 14-sample bank seam in 25% of frames
    if m % 4 == 2:
        seam_pos = int(rng.integers(N, (K_PERIODS - 1) * N))
        tx_seg[seam_pos : seam_pos + 14] = 0.0

    # Channel: direct path + static clutter + moving target 1 + moving target 2
    rx = (
        (amp_direct / TX_AMP) * tx_seg
        + (amp_clutter / TX_AMP) * np.exp(1j * 1.15) * np.roll(tx_seg, clutter_bin)
        + (amp_target / TX_AMP) * np.exp(1j * phi_target[m]) * np.roll(tx_seg, target_bin)
        + (amp_target2 / TX_AMP) * np.exp(1j * phi_target2[m]) * np.roll(tx_seg, target2_bin)
    )

    # Analog baseband LPF
    rx = signal.sosfilt(sos_lpf, rx)

    # Inter-board CFO + random LO phase drift + DC offset + thermal noise
    t_fast = np.arange(K_PERIODS * N) / FS
    phase_err = 2 * np.pi * cfo_true * (t_slow[m] + t_fast) + lo_phase_rw[m]
    rx = rx * np.exp(1j * phase_err) + (12.0 - 9.0j)
    rx += (rng.normal(0, noise_sigma, size=rx.shape) + 1j * rng.normal(0, noise_sigma, size=rx.shape)) / np.sqrt(2)

    # 10-bit ADC quantization & clipping
    rx_qtz = np.clip(np.round(rx.real), -512, 511) + 1j * np.clip(np.round(rx.imag), -512, 511)

    acc, tau0, delta, n_cln, pk_mag, r_ph, cfo_e, prof0 = process_burst(rx_qtz)
    cfo_ests[m] = cfo_e
    clean_counts[m] = n_cln

    idxs = (np.arange(-R_PRE, R_POST) + tau0) % N
    R_mat_ref[m] = acc[idxs]
    ref_clutter_phases[m] = np.angle(R_mat_ref[m, R_PRE + clutter_bin])
    unref_clutter_phases[m] = np.angle((prof0 / np.abs(prof0[tau0]))[idxs[R_PRE + clutter_bin]])
    if m == 10:
        example_profile = np.abs(acc)
        example_tau0 = tau0

# 3. Metrics
prof_db = 20 * np.log10(np.roll(example_profile, -example_tau0) + 1e-12)
prof_db -= prof_db[0]
sidelobe_mask = np.ones(N, dtype=bool)
sidelobe_mask[:18] = False
sidelobe_mask[-18:] = False
pslr_db = -float(np.max(prof_db[sidelobe_mask]))

def circ_std(angles):
    return float(np.sqrt(-2.0 * np.log(max(np.abs(np.mean(np.exp(1j * angles))), 1e-12))))

std_before = circ_std(unref_clutter_phases)
std_after = circ_std(ref_clutter_phases)

clutter_power_before = np.mean(np.abs(R_mat_ref[:, R_PRE + clutter_bin]) ** 2)
R_mti = R_mat_ref - np.mean(R_mat_ref, axis=0, keepdims=True)
clutter_power_after = np.mean(np.abs(R_mti[:, R_PRE + clutter_bin]) ** 2)
clutter_supp_db = 10 * np.log10(clutter_power_before / (clutter_power_after + 1e-15))

win = np.hanning(N_FRAMES)[:, None]
RD = np.fft.fftshift(np.fft.fft(R_mti * win, axis=0), axes=0)
RD_db = 20 * np.log10(np.abs(RD) / (np.max(np.abs(RD)) + 1e-12) + 1e-12)
doppler_hz = np.fft.fftshift(np.fft.fftfreq(N_FRAMES, d=1.0 / PRF))
range_m = np.arange(-R_PRE, R_POST) * (C / FS)

f_stft, t_stft, Zxx = signal.stft(
    R_mti[:, R_PRE + target_bin], fs=PRF, window="hann", nperseg=64, noverlap=56, nfft=128, return_onesided=False
)
f_stft = np.fft.fftshift(f_stft)
Zxx = np.fft.fftshift(Zxx, axes=0)
S_db = 20 * np.log10(np.abs(Zxx) / (np.max(np.abs(Zxx)) + 1e-12) + 1e-12)

print(f"SIM_METRICS: cfo_true={cfo_true:.1f}Hz cfo_est_mean={np.mean(cfo_ests):.1f}Hz cfo_est_std={np.std(cfo_ests):.1f}Hz")
print(f"SIM_METRICS: pslr_db={pslr_db:.2f}dB phase_std_before={std_before:.3f}rad phase_std_after={std_after:.4f}rad")
print(f"SIM_METRICS: clutter_supp_db={clutter_supp_db:.2f}dB clean_periods_min={np.min(clean_counts)} mean={np.mean(clean_counts):.2f}")

# 4. Plot 2x2 verification figure
fig, axs = plt.subplots(2, 2, figsize=(13, 9), dpi=150)
fig.suptitle("ESP32-S3 Non-Coherent Bistatic Radar — DSP Simulation Verification (2480 MHz, 20 MHz LFM N=1024)", fontsize=13, fontweight="bold")

ax = axs[0, 0]
bins_rel = np.arange(-32, 64)
vals_db = prof_db[bins_rel % N]
ax.plot(bins_rel * (C / FS), vals_db, lw=1.5, color="#1f77b4")
ax.axvline(0, color="red", ls="--", lw=1, alpha=0.7, label="Direct Path (0 m)")
ax.axvline(clutter_bin * C / FS, color="orange", ls=":", lw=1.2, label=f"Static Clutter (+{clutter_bin} bin, -18 dB)")
ax.axvline(target_bin * C / FS, color="green", ls=":", lw=1.2, label=f"Moving Target 1 (+{target_bin} bin, -35 dB)")
ax.set_title(f"(a) Pulse-Compressed Range Profile (PSLR = {pslr_db:.1f} dB, Zero Grating Lobes)")
ax.set_xlabel("Bistatic Excess Range (m)")
ax.set_ylabel("Magnitude (dB rel. Direct Path)")
ax.set_ylim(-68, 5)
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="upper right")

ax = axs[0, 1]
ax.plot(t_slow, np.unwrap(unref_clutter_phases), color="#d62728", alpha=0.75, lw=1.2, label=f"Before Ref (wrapped std={std_before:.2f} rad)")
ax.plot(t_slow, ref_clutter_phases, color="#2ca02c", lw=1.6, label=f"After Direct-Path + Sub-bin Ref (std={std_after:.4f} rad)")
ax.set_title("(b) Static Clutter Phase Coherence: Before vs After Direct-Path Ref")
ax.set_xlabel("Slow Time (s)")
ax.set_ylabel("Phase (rad)")
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="best")

ax = axs[1, 0]
r_mask = (range_m >= -30) & (range_m <= 120)
im1 = ax.imshow(
    RD_db[:, r_mask],
    aspect="auto",
    origin="lower",
    extent=[range_m[r_mask][0], range_m[r_mask][-1], doppler_hz[0], doppler_hz[-1]],
    vmin=-40, vmax=0, cmap="inferno",
)
ax.scatter([target_bin * C / FS, target2_bin * C / FS], [6.5, -8.5], s=90, facecolors="none", edgecolors="cyan", lw=1.5, label="Injected Targets")
ax.set_title(f"(c) Range-Doppler Map (MTI Clutter Supp. = {clutter_supp_db:.1f} dB)")
ax.set_xlabel("Bistatic Excess Range (m)")
ax.set_ylabel("Doppler Frequency (Hz)")
ax.legend(fontsize=8, loc="upper right")
fig.colorbar(im1, ax=ax, label="dB")

ax = axs[1, 1]
im2 = ax.imshow(
    S_db,
    aspect="auto",
    origin="lower",
    extent=[t_stft[0], t_stft[-1], f_stft[0], f_stft[-1]],
    vmin=-30, vmax=0, cmap="viridis",
)
ax.plot(t_slow, f_d_inst, color="white", ls="--", lw=1.2, alpha=0.85, label="True Target f_d(t)")
ax.set_title(f"(d) Micro-Doppler Spectrogram (Range Bin +{target_bin} = {target_bin*C/FS:.1f} m)")
ax.set_xlabel("Slow Time (s)")
ax.set_ylabel("Doppler Frequency (Hz)")
ax.legend(fontsize=8, loc="upper right")
fig.colorbar(im2, ax=ax, label="dB")

plt.tight_layout()
out_path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "sim_verification.png")
plt.savefig(out_path)
print("SAVED:", out_path)
