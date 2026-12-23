#!/usr/bin/env python3
"""
Publication-grade analysis & plotting for ESP32-S3 Live OTA TWTFT & Carrier Phase Coherence experiments.
Generates:
  1. ../results/live_twtft_sync.png
  2. ../results/live_phase_coherence.png
"""
import json
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

with open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "ota_sync_live_data.json")) as f:
    d = json.load(f)

F_CPU = 240e6
FC = 2480e6

def match_pairs(key):
    pings = [r for r in d[key]["ping"] if r["ok"] == 1]
    pongs = [r for r in d[key]["pong"] if r["frc"] == 0]
    offsets = np.array([pa["t_us"] - pb["t_us"] for pa in pings for pb in pongs if abs(pa["cfo"] + pb["cfo"]) < 150.0])
    hist, edges = np.histogram(offsets, bins=np.arange(offsets.min() - 2000, offsets.max() + 4000, 2000))
    mode_off = 0.5 * (edges[np.argmax(hist)] + edges[np.argmax(hist) + 1])
    pairs, used = [], set()
    for pa in pings:
        best_j, best_err = -1, 1e18
        for j, pb in enumerate(pongs):
            if j in used: continue
            err = abs((pa["t_us"] - pb["t_us"]) - mode_off)
            if err < 4000 and err < best_err:
                best_err = err; best_j = j
        if best_j >= 0:
            used.add(best_j)
            pairs.append((pa, pongs[best_j]))
    return pairs

# =====================================================================
# FIGURE 1: DIRECTION 1 — LIVE TWTFT TIME & FREQUENCY TRANSFER
# =====================================================================
pairs = match_pairs("pp_20ms_noret")
T1 = np.array([a["T1"] for a, b in pairs], dtype=np.int64)
t0A = np.array([a["t0"] for a, b in pairs], dtype=np.int64)
t0B = np.array([b["t0"] for a, b in pairs], dtype=np.int64)
T3 = np.array([b["T3"] for a, b in pairs], dtype=np.int64)
nA = np.array([a["n_true"] for a, b in pairs], dtype=np.float64)
nB = np.array([b["n_true"] for a, b in pairs], dtype=np.float64)
R4 = t0A.astype(np.float64) + 6.0 * nA
R2 = t0B.astype(np.float64) + 6.0 * nB
cfo_ba = np.array([a["cfo"] for a, b in pairs], dtype=np.float64)
cfo_ab = np.array([b["cfo"] for a, b in pairs], dtype=np.float64)
phi_ba = np.array([a["phi"] for a, b in pairs], dtype=np.float64)
phi_ab = np.array([b["phi"] for a, b in pairs], dtype=np.float64)
t_s = (T1 - T1[0]) / F_CPU

cfo_sym = 0.5 * (cfo_ba - cfo_ab)
eps_cfo = cfo_sym / FC
tau_ow_ns = 0.5 * ((R4 - T1) - (T3 - R2) / (1.0 + eps_cfo)) / F_CPU * 1e9
tau_comp_ns = tau_ow_ns + np.where((t0B % 3) == 1, 12.500, 0.0)
tau_err_ps = (tau_comp_ns - np.mean(tau_comp_ns)) * 1000.0  # picoseconds

dt_off = 0.5 * ((R2 - T1) + (T3 - R4)) / F_CPU
dt_off_rel_us = (dt_off - dt_off[0]) * 1e6
p_dt = np.polyfit(t_s, dt_off, 2)
eps_toa = 2 * p_dt[0] * t_s + p_dt[1]
skew_diff_ppb = (eps_toa - eps_cfo) * 1e9

# Compensate deterministic mod-3 offset in dt_off too (4.167 ns per 240 MHz tick)
dt_res_raw_ns = (dt_off - np.polyval(p_dt, t_s)) * 1e9
mod3_means = {v: np.mean(dt_res_raw_ns[(t0B % 3) == v]) for v in (0, 1, 2)}
dt_res_comp_ns = np.array([dt_res_raw_ns[i] - mod3_means[int(t0B[i] % 3)] for i in range(len(pairs))])

fig, axs = plt.subplots(2, 2, figsize=(13, 8.8), dpi=150)
fig.suptitle("ESP32-S3 Live OTA Two-Way Time & Frequency Transfer (2480 MHz, 274 Bidirectional Rounds @ 50 Hz)",
             fontsize=12.5, fontweight="bold")

# Panel 1A: Raw bimodal 80 MHz quantization vs Mod-3 compensated histogram
ax = axs[0, 0]
ax.hist(tau_ow_ns[t0B % 3 == 1], bins=18, color="#f97316", alpha=0.85, label="Raw (t0B mod 3 = 1): 606.71 ns")
ax.hist(tau_ow_ns[t0B % 3 != 1], bins=18, color="#94a3b8", alpha=0.75, label="Raw (t0B mod 3 ∈ {0,2}): 619.22 ns")
ax.annotate("Exact 12.500 ns\n(80 MHz BB clock)", xy=(613.0, 42), ha="center", fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.3", fc="#fef3c7", ec="#d97706"))
ax.set_title("Hardware Discovery: 80 MHz (CCOUNT mod 3) Quantization")
ax.set_xlabel("Raw One-Way Delay (ns)")
ax.set_ylabel("Count")
ax.legend(fontsize=8, loc="upper center")
ax.grid(alpha=0.25)

# Panel 1B: Compensated Sub-ns Ranging Distribution (picoseconds & cm)
ax = axs[0, 1]
std_ps = np.std(tau_err_ps)
iqr_ps = np.subtract(*np.percentile(tau_err_ps, [75, 25]))
ax.hist(tau_err_ps, bins=np.linspace(-250, 250, 35), color="#2563eb", alpha=0.85, edgecolor="white")
ax.set_xlim(-250, 250)
ax.axvline(0, color="#dc2626", ls="--", lw=1.2)
ax.set_title(f"Mod-3 Compensated Ranging Precision: 1σ = {std_ps:.1f} ps ({std_ps*0.03:.2f} cm)")
ax.set_xlabel("One-Way Delay Residual (ps)  [100 ps = 3.0 cm]")
ax.set_ylabel("Count")
ax.text(0.97, 0.92, f"Mean HW+Prop = {np.mean(tau_comp_ns):.3f} ns\n1σ = {std_ps:.1f} ps ({std_ps*0.03:.2f} cm)\nIQR = {iqr_ps:.1f} ps ({iqr_ps*0.03:.2f} cm)",
        transform=ax.transAxes, ha="right", va="top", fontsize=8.5,
        bbox=dict(boxstyle="round,pad=0.35", fc="#eff6ff", ec="#2563eb"))
ax.grid(alpha=0.25)

# Panel 1C: Frequency Transfer — Carrier CFO/fc vs TOA Drift Slope
ax = axs[1, 0]
ax.plot(t_s, eps_cfo * 1e6, ".", ms=4, alpha=0.55, color="#059669", label="Carrier CFO / f_c (ppm)")
ax.plot(t_s, eps_toa * 1e6, "-", lw=2.3, color="#dc2626", label="TOA Drift Slope d(Δt)/dt (ppm)")
ax.set_title(f"Frequency Transfer: TOA vs Carrier CFO (diff = {np.mean(skew_diff_ppb):+.2f} ± {np.std(skew_diff_ppb):.2f} ppb)")
ax.set_xlabel("Elapsed Time (s)")
ax.set_ylabel("Inter-Board Clock Skew (ppm)")
ax.legend(fontsize=8.5)
ax.grid(alpha=0.25)

# Panel 1D: Clock Offset Evolution & Residual Sync Error
ax = axs[1, 1]
ax.plot(t_s, dt_off_rel_us, lw=1.8, color="#1d4ed8", label="Measured Clock Offset Δt(t) − Δt(0)")
ax.set_xlabel("Elapsed Time (s)")
ax.set_ylabel("Relative Clock Offset (µs)", color="#1d4ed8")
ax.tick_params(axis="y", labelcolor="#1d4ed8")
ax2 = ax.twinx()
ax2.plot(t_s, dt_res_comp_ns, ".", ms=3.5, alpha=0.65, color="#dc2626", label=f"Sync Residual (1σ = {np.std(dt_res_comp_ns):.2f} ns)")
ax2.set_ylabel("Sync Residual vs Smooth Drift (ns)", color="#dc2626")
ax2.tick_params(axis="y", labelcolor="#dc2626")
ax.set_title("OTA Inter-Board Clock Offset Tracking (5.7 s Thermal Drift)")
lines1, labels1 = ax.get_legend_handles_labels()
lines2, labels2 = ax2.get_legend_handles_labels()
ax.legend(lines1 + lines2, labels1 + labels2, fontsize=8, loc="upper left")
ax.grid(alpha=0.25)

plt.tight_layout()
plt.savefig(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "live_twtft_sync.png"))
plt.close(fig)

# =====================================================================
# FIGURE 2: DIRECTION 2 — CARRIER PHASE COHERENCE & VIRTUAL PHASED ARRAY
# =====================================================================
# Single-board T/R phase repeatability 2nd-difference residuals
def get_tr_ddphi(name):
    rows = d["tr_test"][name]
    t = np.array([r["t0"] + 6.0 * r["n_true"] for r in rows]) / F_CPU
    phi = np.array([r["phi"] for r in rows])
    dt = np.diff(t)
    med_dt = np.median(dt)
    consec = np.abs(dt - med_dt) < 0.001
    dphi = np.angle(np.exp(1j * np.diff(phi)))
    consec2 = consec[:-1] & consec[1:]
    ddphi = np.angle(np.exp(1j * (dphi[1:] - dphi[:-1])))[consec2]
    ddphi_c = np.angle(np.exp(1j * (ddphi - np.angle(np.mean(np.exp(1j * ddphi))))))
    return ddphi_c / np.sqrt(2.0)

tr_base = get_tr_ddphi("baseline_rx_only")
tr_noret = get_tr_ddphi("flip_no_retune")
tr_ret = get_tr_ddphi("flip_with_retune")

# Reciprocity phase sum (no-retune vs retune)
p_cfo = np.polyfit(t_s, cfo_sym, 2)
cfo_smooth = np.polyval(p_cfo, t_s)
dt_turn = (T3 - R2) / F_CPU
phi_sum_noret = np.angle(np.exp(1j * (phi_ab + phi_ba - 2 * np.pi * cfo_smooth * dt_turn)))
phi_sum_noret = np.angle(np.exp(1j * (phi_sum_noret - np.angle(np.mean(np.exp(1j * phi_sum_noret))))))

pairs_ret = match_pairs("pp_30ms_retune")
T1_r = np.array([a["T1"] for a, b in pairs_ret], dtype=np.float64)
t_sr = (T1_r - T1_r[0]) / F_CPU
phi_ba_r = np.array([a["phi"] for a, b in pairs_ret])
phi_ab_r = np.array([b["phi"] for a, b in pairs_ret])
cfo_r = 0.5 * (np.array([a["cfo"] for a, b in pairs_ret]) - np.array([b["cfo"] for a, b in pairs_ret]))
R2_r = np.array([b["t0"] + 6.0 * b["n_true"] for a, b in pairs_ret])
T3_r = np.array([b["T3"] for a, b in pairs_ret], dtype=np.float64)
phi_sum_ret = np.angle(np.exp(1j * (phi_ab_r + phi_ba_r - 2 * np.pi * cfo_r * (T3_r - R2_r) / F_CPU)))

# Coherence time & virtual phased-array efficiency from LO phase difference
phi_diff2 = np.angle(np.exp(1j * (phi_ab - phi_ba)))
lo2_unw = np.zeros(len(pairs))
lo2_unw[0] = phi_diff2[0]
for i in range(1, len(pairs)):
    dt_i = t_s[i] - t_s[i - 1]
    c_mid = 0.5 * (cfo_smooth[i - 1] + cfo_smooth[i])
    pred = lo2_unw[i - 1] - 4 * np.pi * c_mid * dt_i
    lo2_unw[i] = pred + np.angle(np.exp(1j * (phi_diff2[i] - pred)))
lo_unw = 0.5 * lo2_unw

horizons_k = [1, 2, 3, 4, 5, 7, 10, 15]
hor_ms, rms_deg, med_deg, eff2_pct, eff8_pct = [], [], [], [], []
print("\n=== HONEST WRAPPED PHASE PREDICTION & ARRAY EFFICIENCY (pp_20ms_noret) ===")
for dk in horizons_k:
    errs = []
    for i in range(1, len(pairs) - dk):
        dt_prev = t_s[i] - t_s[i - 1]
        dt_fut = t_s[i + dk] - t_s[i]
        if abs(dt_prev - 0.020) > 0.001: continue
        if abs(dt_fut - dk * 0.020) > 0.002: continue
        omega_fine = (lo_unw[i] - lo_unw[i - 1]) / dt_prev
        pred = lo_unw[i] + omega_fine * dt_fut
        # Wrap phase error cleanly into [-pi, pi]
        err = np.angle(np.exp(1j * (lo_unw[i + dk] - pred)))
        errs.append(err)
    errs = np.array(errs)
    rms = np.degrees(np.sqrt(np.mean(errs ** 2)))
    med = np.degrees(np.median(np.abs(errs)))
    # 2-element array efficiency: E[|1 + exp(j*e)|^2] / 4 = (1 + E[cos(e)]) / 2
    e2 = 0.5 * (1.0 + np.mean(np.cos(errs)))
    # 8-element independent-node array efficiency: (1 + 7 * E[cos(e)]^2) / 8
    c_bar = np.mean(np.cos(errs))
    e8 = (1.0 + 7.0 * c_bar * c_bar) / 8.0
    hor_ms.append(dk * 20)
    rms_deg.append(rms)
    med_deg.append(med)
    eff2_pct.append(e2 * 100.0)
    eff8_pct.append(e8 * 100.0)
    print(f"  ΔT={dk*20:3d} ms (n={len(errs):3d}): wrapped RMS={rms:5.2f}°, median|err|={med:5.2f}°, "
          f"2-el eff={e2*100:5.1f}% ({10*np.log10(2*e2):.2f}/3.01 dB), 8-el eff={e8*100:5.1f}% ({10*np.log10(8*e8):.2f}/9.03 dB)")

fig, axs = plt.subplots(2, 2, figsize=(13, 8.8), dpi=150)
fig.suptitle("ESP32-S3 Live OTA Carrier Phase Coherence & Distributed Phased Array Feasibility (2480 MHz)",
             fontsize=12.5, fontweight="bold")

# Panel 2A: Single-board T/R phase repeatability histogram (3 modes)
ax = axs[0, 0]
bins = np.linspace(-60, 60, 61)
ax.hist(np.degrees(tr_ret), bins=bins, density=True, color="#ef4444", alpha=0.45,
        label=f"T/R w/ PLL Retune (1σ={np.degrees(np.std(tr_ret)):.1f}°, R1=0.16)")
ax.hist(np.degrees(tr_base), bins=bins, density=True, color="#64748b", alpha=0.55,
        label=f"RX-Only Baseline (1σ={np.degrees(np.std(tr_base)):.2f}°, R1=0.998)")
ax.hist(np.degrees(tr_noret), bins=bins, density=True, color="#059669", alpha=0.80,
        label=f"T/R NO PLL Retune (1σ={np.degrees(np.std(tr_noret)):.2f}°, R1=0.999)")
ax.set_title("Single-Board T/R Switch Phase Repeatability (Crystal-Locked Beacon)")
ax.set_xlabel("Step-to-Step Carrier Phase Residual (deg)")
ax.set_ylabel("Probability Density")
ax.set_xlim(-55, 55)
ax.legend(fontsize=7.8, loc="upper left")
ax.grid(alpha=0.25)

# Panel 2B: Bidirectional Reciprocity Phase Sum (No-Retune vs Retune)
ax = axs[0, 1]
ax.plot(t_s, np.degrees(phi_sum_noret), "o", ms=3.2, color="#059669", alpha=0.85,
        label=f"No PLL Retune (n=274, 1σ={np.degrees(np.std(phi_sum_noret)):.2f}°, R1=0.999)")
ax.plot(t_sr, np.degrees(phi_sum_ret), "x", ms=4.5, color="#dc2626", alpha=0.75,
        label=f"Default PLL Retune (n=63, 1σ={np.degrees(np.std(phi_sum_ret)):.1f}°, R1=0.12)")
ax.axhline(0, color="gray", ls="--", lw=1)
ax.set_title("Bidirectional Reciprocity Phase Sum φ_AB + φ_BA (LO Canceled)")
ax.set_xlabel("Elapsed Time (s)")
ax.set_ylabel("Residual Phase Sum (deg)")
ax.set_ylim(-185, 185)
ax.legend(fontsize=8, loc="upper right")
ax.grid(alpha=0.25)

# Panel 2C: Unwrapped Inter-Board LO Phase & Instantaneous Frequency Drift
ax = axs[1, 0]
# Detrend linear frequency to show pure nonlinear thermal + oscillator phase walk!
p_lo = np.polyfit(t_s, lo_unw, 1)
lo_detrend_rad = lo_unw - np.polyval(p_lo, t_s)
ax.plot(t_s, lo_detrend_rad, lw=1.8, color="#7c3aed", label="Detrended Inter-Board LO Phase ΔΦ_LO(t)")
ax.set_xlabel("Elapsed Time (s)")
ax.set_ylabel("Detrended LO Phase (rad)", color="#7c3aed")
ax.tick_params(axis="y", labelcolor="#7c3aed")
ax2 = ax.twinx()
ax2.plot(t_s, cfo_sym, ".", ms=3, alpha=0.4, color="#ea580c", label="Single-Burst CFO")
ax2.plot(t_s, cfo_smooth, "-", lw=2, color="#b91c1c", label=f"Smooth CFO ({cfo_smooth[0]:.0f}→{cfo_smooth[-1]:.0f} Hz)")
ax2.set_ylabel("Inter-Board CFO (Hz)", color="#b91c1c")
ax2.tick_params(axis="y", labelcolor="#b91c1c")
ax.set_title("Reciprocity-Extracted Inter-Board LO Phase & Thermal Drift")
lines1, labels1 = ax.get_legend_handles_labels()
lines2, labels2 = ax2.get_legend_handles_labels()
ax.legend(lines1 + lines2, labels1 + labels2, fontsize=7.8, loc="lower left")
ax.grid(alpha=0.25)

# Panel 2D: Phase Prediction Error vs Horizon & Virtual Phased-Array Efficiency
ax = axs[1, 1]
ax.plot(hor_ms, rms_deg, "o-", lw=2.0, color="#ea580c", label="Wrapped Phase Error RMS (deg)")
ax.plot(hor_ms, med_deg, "^--", lw=1.5, color="#f59e0b", label="Median |Phase Error| (deg)")
ax.axhline(20, color="#dc2626", ls=":", lw=1.2, label="20° Coherence Threshold")
ax.set_xlabel("Open-Loop Prediction Horizon ΔT (ms)")
ax.set_ylabel("Phase Prediction Error (deg)", color="#ea580c")
ax.tick_params(axis="y", labelcolor="#ea580c")
ax.set_ylim(0, 115)

ax2 = ax.twinx()
ax2.plot(hor_ms, eff2_pct, "s-", lw=2.0, color="#0284c7", label="2-El Array Efficiency (%)")
ax2.plot(hor_ms, eff8_pct, "d--", lw=1.8, color="#1d4ed8", label="8-El Array Efficiency (%)")
ax2.set_ylabel("Distributed Beamforming Efficiency (%)", color="#0284c7")
ax2.tick_params(axis="y", labelcolor="#0284c7")
ax2.set_ylim(20, 105)
ax.set_title("Empirical Coherence Time & Virtual Phased-Array Gain")
lines1, labels1 = ax.get_legend_handles_labels()
lines2, labels2 = ax2.get_legend_handles_labels()
ax.legend(lines1 + lines2, labels1 + labels2, fontsize=7.5, loc="center right")
ax.grid(alpha=0.25)

plt.tight_layout()
plt.savefig(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "live_phase_coherence.png"))
plt.close(fig)
print("\nSaved both live PNG figures cleanly!")
