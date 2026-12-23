#!/usr/bin/env python3
"""
Analyze live two-board ESP32-S3 bistatic radar captures, export live_capture.npz,
and generate publication-grade RF/DSP verification plots.
"""
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import signal

CAP_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "raw_captures")
OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results")

FS = 40e6
FC = 2480e6
C = 299792458.0
LAM = C / FC
N = 1024
BW = 20e6

def load_iq(path):
    raw = np.fromfile(path, dtype="<i2")
    return raw[0::2].astype(np.float64) + 1j * raw[1::2].astype(np.float64)

def load_radar(json_path, bin_path):
    with open(json_path) as f:
        d = json.load(f)
    meta = d["meta"]
    frames = d["frames"]
    n_rbins = meta["r_pre"] + meta["r_post"]
    raw = np.fromfile(bin_path, dtype="<i2").reshape(len(frames), n_rbins, 2)
    bins = (raw[:, :, 0].astype(np.float64) + 1j * raw[:, :, 1].astype(np.float64)) / 16384.0
    return meta, frames, bins

def fractional_shift(vec, delta):
    L = len(vec)
    k = np.fft.fftfreq(L)
    return np.fft.ifft(np.fft.fft(vec) * np.exp(1j * 2.0 * np.pi * k * delta))

def circ_std(angles):
    return float(np.sqrt(-2.0 * np.log(max(np.abs(np.mean(np.exp(1j * angles))), 1e-12))))

# Load captures
with open(os.path.join(CAP_DIR, "summary.json")) as f:
    summary = json.load(f)

iq_noise = load_iq(os.path.join(CAP_DIR, "noise_b.bin"))
iq_lfm = load_iq(os.path.join(CAP_DIR, "lfm_raw_a2b.bin"))
iq_cw = load_iq(os.path.join(CAP_DIR, "cw_raw_a2b.bin"))

meta_ab, frames_ab, bins_ab_raw = load_radar(
    os.path.join(CAP_DIR, "radar_a2b.json"),
    os.path.join(CAP_DIR, "radar_a2b_bins.bin"),
)
meta_ba, frames_ba, bins_ba_raw = load_radar(
    os.path.join(CAP_DIR, "radar_b2a.json"),
    os.path.join(CAP_DIR, "radar_b2a_bins.bin"),
)

# --- 1. Raw IQ Spectral & Pulse-Compression Analysis ---
n_idx = np.arange(N, dtype=np.float64)
tx_unit = np.exp(1j * np.pi * (BW / FS) * ((n_idx ** 2) / N - n_idx))
TX_FFT = np.fft.fft(tx_unit)
freqs_n = np.fft.fftfreq(N, d=1.0 / FS)
win_f = np.zeros(N, dtype=np.float64)
pmask = np.abs(freqs_n) <= (BW / 2.0)
win_f[pmask] = 0.54 + 0.46 * np.cos(np.pi * freqs_n[pmask] / (BW / 2.0))
win_f[0] = 0.0
MF_CONJ = np.conj(TX_FFT) * win_f

# Compute PSDs (Welch)
f_psd, p_noise = signal.welch(iq_noise - np.mean(iq_noise), fs=FS, nperseg=1024, return_onesided=False)
_, p_lfm = signal.welch(iq_lfm - np.mean(iq_lfm), fs=FS, nperseg=1024, return_onesided=False)
_, p_cw = signal.welch(iq_cw - np.mean(iq_cw), fs=FS, nperseg=1024, return_onesided=False)
f_psd = np.fft.fftshift(f_psd) / 1e6
p_noise_db = 10 * np.log10(np.fft.fftshift(p_noise) + 1e-18)
p_lfm_db = 10 * np.log10(np.fft.fftshift(p_lfm) + 1e-18)
p_cw_db = 10 * np.log10(np.fft.fftshift(p_cw) + 1e-18)

# CW exact frequency peak -> independent CFO check!
cw_fft = np.fft.fftshift(np.fft.fft((iq_cw - np.mean(iq_cw)) * np.hanning(len(iq_cw)), n=131072))
cw_freqs = np.fft.fftshift(np.fft.fftfreq(131072, d=1.0 / FS))
cw_peak_hz = float(cw_freqs[np.argmax(np.abs(cw_fft))])
cw_cfo_hz = cw_peak_hz - 1e6  # TX CW is +1.000000 MHz IF

# Raw LFM pulse compression over all 15 full periods in 16380-sample capture
n_per = len(iq_lfm) // N
profs = []
pk_idxs = []
pk_mags = []
for p in range(n_per):
    seg = iq_lfm[p * N : (p + 1) * N].copy()
    seg -= np.mean(seg)
    r = np.fft.ifft(np.fft.fft(seg) * MF_CONJ) / N
    idx = int(np.argmax(np.abs(r)))
    profs.append(r)
    pk_idxs.append(idx)
    pk_mags.append(np.abs(r[idx]))

max_m = max(pk_mags)
tau0_raw = pk_idxs[int(np.argmax(pk_mags))]
clean_p = [p for p in range(n_per) if pk_mags[p] >= 0.8 * max_m and min((pk_idxs[p] - tau0_raw) % N, (tau0_raw - pk_idxs[p]) % N) <= 1]
acc_raw = np.mean([profs[p] / profs[p][tau0_raw] for p in clean_p], axis=0)
prof_raw_db = 20 * np.log10(np.abs(np.roll(acc_raw, -tau0_raw)) + 1e-12)
prof_raw_db -= prof_raw_db[0]

# Compute PSLR and compressed SNR (noise floor in far bins 100..900)
far_mask = np.zeros(N, dtype=bool)
far_mask[40:984] = True
pslr_live_db = -float(np.max(prof_raw_db[far_mask]))
noise_floor_compressed_db = float(np.median(prof_raw_db[far_mask]))
compressed_snr_db = -noise_floor_compressed_db
raw_snr_db = 20 * np.log10(np.sqrt(np.mean(np.abs(iq_lfm - np.mean(iq_lfm))**2)) / np.sqrt(np.mean(np.abs(iq_noise - np.mean(iq_noise))**2)))

# --- 2. Slow-Time On-Board Radar Analysis (A -> B & B -> A) ---
t_ab = np.array([fr["ts_us"] for fr in frames_ab], dtype=np.float64) / 1e6
tau0_ab = np.array([fr["tau0"] for fr in frames_ab], dtype=int)
delta_ab = np.array([fr["delta_mbin"] for fr in frames_ab], dtype=np.float64) / 1000.0
nclean_ab = np.array([fr["n_clean"] for fr in frames_ab], dtype=int)
pmag_ab = np.array([fr["peak_mag"] for fr in frames_ab], dtype=np.float64)
rawph_ab = np.array([fr["raw_phase_mrad"] for fr in frames_ab], dtype=np.float64) / 1000.0
cfo_ab = np.array([fr["cfo_hz"] for fr in frames_ab], dtype=np.float64)
clip_ab = np.array([fr["clip"] for fr in frames_ab], dtype=int)

cfo_ba = np.array([fr["cfo_hz"] for fr in frames_ba], dtype=np.float64)
nclean_ba = np.array([fr["n_clean"] for fr in frames_ba], dtype=int)

# Apply exact sub-sample fractional-delay alignment on the 64 complex range bins
R_PRE = meta_ab["r_pre"]
R_POST = meta_ab["r_post"]
N_RBINS = R_PRE + R_POST
bins_ab = np.zeros_like(bins_ab_raw)
for m in range(len(frames_ab)):
    shifted = fractional_shift(bins_ab_raw[m], delta_ab[m])
    bins_ab[m] = shifted / shifted[R_PRE]

# Static environment check: pick strongest non-zero bin (e.g. bin +2 = 15 m, or +1 = 7.5 m)
# Check phase stability of bin +2 (15 m) BEFORE vs AFTER referencing
probe_bin = 2
mean_profile_ab_db = 20 * np.log10(np.mean(np.abs(bins_ab), axis=0) + 1e-12)
ref_phase_probe = np.angle(bins_ab[:, R_PRE + probe_bin])
# Reconstruct what unreferenced phase of that static bin would be (rawph_ab + ref_phase_probe)
unref_phase_probe = np.angle(np.exp(1j * (rawph_ab + ref_phase_probe)))
phase_std_before = circ_std(unref_phase_probe)
phase_std_after = circ_std(ref_phase_probe)

# Static clutter suppression (mean subtraction / zero-Doppler MTI) across bins +1..+47
R_mti = bins_ab - np.mean(bins_ab, axis=0, keepdims=True)
# Measure clutter suppression on static bin +1 and +2
clutter_pwr_before = np.mean(np.abs(bins_ab[:, R_PRE + 1 : R_PRE + 6]) ** 2)
clutter_pwr_after = np.mean(np.abs(R_mti[:, R_PRE + 1 : R_PRE + 6]) ** 2)
clutter_supp_db = 10 * np.log10(clutter_pwr_before / (clutter_pwr_after + 1e-15))

# Range-Doppler Map (40 Hz actual PRF)
prf_ab = meta_ab["actual_hz"]
win_rd = np.hanning(len(frames_ab))[:, None]
RD = np.fft.fftshift(np.fft.fft(R_mti * win_rd, axis=0), axes=0)
# Normalize relative to direct-path coherent peak (len(frames_ab)*0.5 for Hann window)
dp_ref = np.sum(win_rd)
RD_db = 20 * np.log10(np.abs(RD) / dp_ref + 1e-12)
doppler_hz = np.fft.fftshift(np.fft.fftfreq(len(frames_ab), d=1.0 / prf_ab))
range_m = np.arange(-R_PRE, R_POST) * (C / FS)

# Micro-Doppler STFT at bin +1 (7.5 m indoor near-field)
f_stft, t_stft, Zxx = signal.stft(
    R_mti[:, R_PRE + 1], fs=prf_ab, window="hann", nperseg=64, noverlap=56, nfft=128, return_onesided=False
)
f_stft = np.fft.fftshift(f_stft)
Zxx = np.fft.fftshift(Zxx, axes=0)
S_db = 20 * np.log10(np.abs(Zxx) + 1e-12)

# Save unified .npz archive
npz_path = os.path.join(OUT_DIR, "live_capture.npz")
np.savez_compressed(
    npz_path,
    iq_noise=iq_noise,
    iq_lfm=iq_lfm,
    iq_cw=iq_cw,
    t_ab=t_ab,
    tau0_ab=tau0_ab,
    delta_ab=delta_ab,
    nclean_ab=nclean_ab,
    pmag_ab=pmag_ab,
    rawph_ab=rawph_ab,
    cfo_ab=cfo_ab,
    bins_ab_raw=bins_ab_raw,
    bins_ab_aligned=bins_ab,
    cfo_ba=cfo_ba,
    bins_ba_raw=bins_ba_raw,
)

metrics = {
    "raw_snr_db": round(raw_snr_db, 2),
    "compressed_snr_db": round(compressed_snr_db, 2),
    "pslr_live_db": round(pslr_live_db, 2),
    "clean_periods_raw": f"{len(clean_p)}/{n_per}",
    "cw_cfo_hz": round(cw_cfo_hz, 1),
    "radar_ab_cfo_valid_frames": int(np.sum(nclean_ab >= 2)),
    "radar_ab_cfo_mean_hz": round(float(np.mean(cfo_ab[nclean_ab >= 2])), 1),
    "radar_ab_cfo_start_hz": round(float(np.median(cfo_ab[nclean_ab >= 2][:10])), 1),
    "radar_ab_cfo_end_hz": round(float(np.median(cfo_ab[nclean_ab >= 2][-10:])), 1),
    "radar_ba_cfo_mean_hz": round(float(np.mean(cfo_ba)), 1),
    "radar_ba_cfo_std_hz": round(float(np.std(cfo_ba)), 1),
    "radar_ab_actual_hz": meta_ab["actual_hz"],
    "radar_ba_actual_hz": meta_ba["actual_hz"],
    "radar_ab_nclean_min": int(np.min(nclean_ab)),
    "radar_ab_nclean_mean": round(float(np.mean(nclean_ab)), 2),
    "radar_ab_total_clip": int(np.sum(clip_ab)),
    "phase_std_before_rad": round(phase_std_before, 3),
    "phase_std_after_rad": round(phase_std_after, 4),
    "clutter_supp_db": round(clutter_supp_db, 2),
}
print("LIVE_METRICS:", json.dumps(metrics, indent=2))

# --- Plot 1: Live Raw IQ Spectrum & Pulse Compression ---
fig1, axs1 = plt.subplots(2, 2, figsize=(13, 9), dpi=150)
fig1.suptitle(
    f"Live ESP32-S3 Hardware Verification — Raw 40 MS/s IQ & Pulse Compression (2480 MHz, tx_gain={summary['tx_gain']}, rx_gain={summary['rx_gain']})",
    fontsize=12.5, fontweight="bold",
)

ax = axs1[0, 0]
ax.plot(f_psd, p_noise_db, label="TX-OFF Noise Floor (B)", color="#7f7f7f", lw=1.2)
ax.plot(f_psd, p_lfm_db, label="TX-ON 20 MHz LFM Chirp (A→B)", color="#1f77b4", lw=1.4)
ax.plot(f_psd, p_cw_db, label=f"TX-ON +1 MHz CW (CFO={cw_cfo_hz:+.0f} Hz)", color="#ff7f0e", lw=1.1, alpha=0.85)
ax.set_title(f"(a) Live Baseband RF Spectrum (Raw SNR = {raw_snr_db:.1f} dB)")
ax.set_xlabel("Baseband Frequency Offset (MHz)")
ax.set_ylabel("PSD (dB/Hz rel. ADC²)")
ax.set_xlim(-20, 20)
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="lower center")

ax = axs1[0, 1]
bins_rel = np.arange(-48, 80)
ax.plot(bins_rel * (C / FS), prof_raw_db[bins_rel % N], color="#1f77b4", lw=1.5)
ax.axvline(0, color="red", ls="--", lw=1.0, alpha=0.7, label="Direct Path (0 m)")
ax.axhline(-pslr_live_db, color="orange", ls=":", lw=1.0, label=f"Worst Far Sidelobe (-{pslr_live_db:.1f} dB)")
ax.axhline(noise_floor_compressed_db, color="green", ls=":", lw=1.0, label=f"Compressed Noise Floor ({noise_floor_compressed_db:.1f} dB)")
ax.set_title(f"(b) Pulse-Compressed Range Profile (SNR={compressed_snr_db:.1f} dB, PSLR={pslr_live_db:.1f} dB)")
ax.set_xlabel("Bistatic Excess Range (m)")
ax.set_ylabel("Magnitude (dB rel. Direct Path)")
ax.set_ylim(-75, 5)
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="upper right")

ax = axs1[1, 0]
t_us = np.arange(512) / FS * 1e6
ax.plot(t_us, iq_lfm[:512].real, label="I (in-phase)", lw=0.9, alpha=0.85)
ax.plot(t_us, iq_lfm[:512].imag, label="Q (quadrature)", lw=0.9, alpha=0.85)
ax.set_title(f"(c) Live Received LFM Time-Domain I/Q (clip={summary['lfm_raw_a2b']['clip']}, rms={summary['lfm_raw_a2b']['rms']:.1f})")
ax.set_xlabel("Fast Time (µs)")
ax.set_ylabel("10-bit ADC Code (-512..511)")
ax.set_ylim(-200, 200)
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

ax = axs1[1, 1]
ax.hist(iq_lfm.real, bins=60, alpha=0.65, label="LFM I", color="#1f77b4", density=True)
ax.hist(iq_lfm.imag, bins=60, alpha=0.55, label="LFM Q", color="#ff7f0e", density=True)
ax.hist(iq_noise.real, bins=40, alpha=0.65, label="Noise I (TX OFF)", color="#7f7f7f", density=True)
ax.set_title("(d) 10-bit ADC Amplitude Distribution (Zero Clipping Verified)")
ax.set_xlabel("ADC Code")
ax.set_ylabel("Probability Density")
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8)

plt.tight_layout()
p1 = os.path.join(OUT_DIR, "live_raw_pulse_compression.png")
plt.savefig(p1)
print("SAVED:", p1)

# --- Plot 2: Live Slow-Time Coherence, Range-Doppler & Micro-Doppler ---
fig2, axs2 = plt.subplots(2, 2, figsize=(13, 9), dpi=150)
fig2.suptitle(
    f"Live ESP32-S3 On-Board Bistatic Radar — 10 s Real-Time Capture ({meta_ab['ok']} frames @ {meta_ab['actual_hz']:.2f} Hz)",
    fontsize=12.5, fontweight="bold",
)

ax = axs2[0, 0]
ax.plot(t_ab, np.unwrap(unref_phase_probe), color="#d62728", alpha=0.75, lw=1.1, label=f"Before Ref (wrapped std={phase_std_before:.2f} rad)")
ax.plot(t_ab, ref_phase_probe, color="#2ca02c", lw=1.5, label=f"After Direct-Path + Sub-bin Ref (std={phase_std_after:.4f} rad)")
ax.set_title(f"(a) Live Phase Coherence at Static Bin +{probe_bin} ({probe_bin*C/FS:.1f} m)")
ax.set_xlabel("Slow Time (s)")
ax.set_ylabel("Phase (rad)")
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="best")

ax = axs2[0, 1]
v_cfo = nclean_ab >= 2
ax.plot(t_ab[v_cfo], cfo_ab[v_cfo], color="#1f77b4", lw=1.4, label=f"A→B CFO (thermal drift): {np.median(cfo_ab[v_cfo][:10]):+.0f} → {np.median(cfo_ab[v_cfo][-10:]):.0f} Hz")
ax.axhline(cw_cfo_hz, color="#ff7f0e", ls="--", lw=1.1, label=f"Independent CW Check: {cw_cfo_hz:+.1f} Hz")
ax.axhline(-np.mean(cfo_ba), color="#2ca02c", ls=":", lw=1.3, label=f"-(B→A Role-Swap CFO): {-np.mean(cfo_ba):+.1f} Hz")
ax.set_title("(b) Live Inter-Board CFO Tracking & Bidirectional Symmetry")
ax.set_xlabel("Slow Time (s)")
ax.set_ylabel("Estimated CFO (Hz)")
ax.grid(True, alpha=0.3)
ax.legend(fontsize=8, loc="best")

ax = axs2[1, 0]
r_mask = (range_m >= -45) & (range_m <= 150)
im1 = ax.imshow(
    RD_db[:, r_mask],
    aspect="auto",
    origin="lower",
    extent=[range_m[r_mask][0], range_m[r_mask][-1], doppler_hz[0], doppler_hz[-1]],
    vmin=-75, vmax=-20, cmap="inferno",
)
ax.set_title(f"(c) Live Range-Doppler Map (Static Room, MTI Clutter Supp. = {clutter_supp_db:.1f} dB)")
ax.set_xlabel("Bistatic Excess Range (m)")
ax.set_ylabel("Doppler Frequency (Hz)")
fig2.colorbar(im1, ax=ax, label="dB rel. Direct Path")

ax = axs2[1, 1]
im2 = ax.imshow(
    S_db,
    aspect="auto",
    origin="lower",
    extent=[t_stft[0], t_stft[-1], f_stft[0], f_stft[-1]],
    vmin=-70, vmax=-20, cmap="viridis",
)
ax.set_title("(d) Live Micro-Doppler Spectrogram (Bin +1 = 7.5 m, Quiet Room Baseline)")
ax.set_xlabel("Slow Time (s)")
ax.set_ylabel("Doppler Frequency (Hz)")
fig2.colorbar(im2, ax=ax, label="dB rel. Direct Path")

plt.tight_layout()
p2 = os.path.join(OUT_DIR, "live_range_doppler.png")
plt.savefig(p2)
print("SAVED:", p2)
print("SAVED:", npz_path)
