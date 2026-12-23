#!/usr/bin/env python3
import json
import math
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["figure.dpi"] = 160
plt.rcParams["font.size"] = 10
plt.rcParams["axes.grid"] = True
plt.rcParams["grid.alpha"] = 0.3

RES_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results")
d1 = json.load(open(f"{RES_DIR}/stepped_freq_live.json"))
d2 = json.load(open(f"{RES_DIR}/stepped_freq_live_v2.json"))
extra = json.load(open(f"{RES_DIR}/gap_sanity_extra.json"))

C0 = 299792458.0


def wrap_pi(x):
    return (x + np.pi) % (2 * np.pi) - np.pi


def circ_stats(angles):
    a = np.asarray(angles, dtype=float)
    z = np.mean(np.exp(1j * a))
    mu = float(np.angle(z))
    R = float(abs(z))
    diffs = wrap_pi(a - mu)
    return float(np.degrees(np.std(diffs))), R, mu


# ============================================================
# 1. PLL LOCK MAP
# ============================================================
pll_a = d1["pll_scan_a"]
pll_b = d1["pll_scan_b"]

# Collect RF sanity check results (combining v2 and extra)
rf_verified = {}
for st in d2["gap_sanity_rf"]:
    f = st["freq_mhz"]
    ok_a = [p for p in st["pings"] if p["ok"] == 1]
    ok_b = st["pongs"]
    if ok_b:
        rf_verified[f] = {
            "a_ok": len(ok_a), "b_ok": len(ok_b),
            "snr_b": float(np.mean([p["snr_db"] for p in ok_b])),
            "cfo_b": float(np.mean([p["cfo_hz"] for p in ok_b])),
            "tx_gain": 0,
        }
for r in extra:
    if r["b_ok"] > 0:
        rf_verified[r["f"]] = {
            "a_ok": r["a_ok"], "b_ok": r["b_ok"],
            "snr_b": r["snr_b"], "cfo_b": r["cfo_b"],
            "tx_gain": r["tx_gain"],
        }

# Plot 1: PLL Lock Map
fig, axes = plt.subplots(3, 1, figsize=(11, 8.2), sharex=True)

fa = np.array([r["mhz"] for r in pll_a])
wa = np.array([r["vco_win"] for r in pll_a])
ca = np.array([r["cap1"] for r in pll_a])
ra = np.array([r["rx_rms"] for r in pll_a])

fb = np.array([r["mhz"] for r in pll_b])
wb = np.array([r["vco_win"] for r in pll_b])
cb = np.array([r["cap1"] for r in pll_b])
rb = np.array([r["rx_rms"] for r in pll_b])

doc_segs = [(1840, 1880), (1930, 2020), (2110, 2200), (2350, 2360), (2400, 2483.5), (2620, 2690)]
gap_segs = [(1880, 1930), (2020, 2110), (2200, 2350), (2360, 2400), (2483.5, 2620)]

for ax in axes:
    for lo, hi in doc_segs:
        ax.axvspan(lo, hi, color="#d4edda", alpha=0.45, zorder=0)
    for lo, hi in gap_segs:
        ax.axvspan(lo, hi, color="#fff3cd", alpha=0.45, zorder=0)
    ax.axvline(2210, color="#6c757d", ls="--", lw=1.0, alpha=0.8)

ax = axes[0]
ax.plot(fa, (wa == 0).astype(int) + 0.04, "o-", ms=3, lw=1.2, color="#1f77b4", label="Board A in-window (1840–2786 MHz)")
ax.plot(fb, (wb == 0).astype(int) - 0.04, "s-", ms=3, lw=1.2, color="#d62728", label="Board B in-window (1847–2209 & 2216–2791 MHz)")
for f, info in sorted(rf_verified.items()):
    ax.plot(f, 1.0, "*", ms=10, color="#2ca02c", zorder=5)
ax.plot([], [], "*", ms=10, color="#2ca02c", label="RF link verified (tx_gain=0, SNR>30 dB)")
ax.set_yticks([0, 1])
ax.set_yticklabels(["Out (-ERANGE)", "In-Window (0)"])
ax.set_ylim(-0.2, 1.25)
ax.set_title("ESP32-S3 RFPLL Lock Map (1750–2800 MHz, RX-only scan; green=documented, yellow=gaps)")
ax.legend(loc="lower right", fontsize=8.5)
ax.text(2214, 0.25, "5/6 divider\nhandoff\n2210 MHz", fontsize=8, color="#495057")

ax = axes[1]
ax.plot(fa, ca, ".-", ms=3, lw=1.1, color="#1f77b4", label="Board A VCO cap (0x62:1)")
ax.plot(fb, cb, ".-", ms=3, lw=1.1, color="#d62728", label="Board B VCO cap (0x62:1)")
ax.set_ylabel("VCO Cap Code")
ax.legend(loc="upper right", fontsize=8.5)

ax = axes[2]
ax.plot(fa, ra, ".-", ms=3, lw=1.0, color="#1f77b4", label="Board A RX noise RMS (gain=45)")
ax.plot(fb, rb, ".-", ms=3, lw=1.0, color="#d62728", label="Board B RX noise RMS (gain=45)")
ax.set_ylabel("RX Noise RMS (LSB)")
ax.set_xlabel("LO Frequency (MHz)")
ax.set_xlim(1750, 2800)
ax.legend(loc="upper right", fontsize=8.5)

plt.tight_layout()
plt.savefig(f"{RES_DIR}/pll_lock_map.png")
plt.close()


# ============================================================
# 2. ISM SFCW RECIPROCITY PHASE CALIBRATION (2402..2482 MHz)
# ============================================================
# Use per-step mean CFO (averages out single-burst CFO noise while tracking thermal drift!)
by_f = {}
for sw_obj in d2["ism_sfcw_4mhz"]:
    sw = sw_obj["sweep"]
    for st in sw_obj["steps"]:
        f = st["freq_mhz"]
        pings_ok = [p for p in st["pings"] if p["ok"] == 1]
        pongs_ok = [p for p in st["pongs"] if p["frc"] == 0]
        if not pings_ok or not pongs_ok:
            continue
        n_match = min(len(pings_ok), len(pongs_ok))
        raw_pairs = []
        for i in range(1, n_match + 1):
            pi, pg = pings_ok[-i], pongs_ok[-i]
            if abs(pi["cfo_hz"] + pg["cfo_hz"]) < 100.0:
                cfo_ab = 0.5 * (pg["cfo_hz"] - pi["cfo_hz"])
                dt_turn = (pg["T3"] - (pg["t0"] + 6.0 * pg["n_true"])) / 240e6
                raw_pairs.append((pi, pg, cfo_ab, dt_turn))
        if not raw_pairs:
            continue
        cfo_step = float(np.median([x[2] for x in raw_pairs]))
        step_recs = []
        for (pi, pg, cfo_ab, dt_turn) in raw_pairs:
            phi_sum = wrap_pi(pg["phi0"] + pi["phi0"] + 2 * np.pi * cfo_step * dt_turn)
            step_recs.append({
                "sw": sw, "phi_ab": pg["phi0"], "phi_ba": pi["phi0"],
                "phi_sum": phi_sum, "cfo_step": cfo_step,
                "mag": math.sqrt(pi["pk_mag"] * pg["pk_mag"]),
                "snr": 0.5 * (pi["snr_db"] + pg["snr_db"]),
            })
        by_f.setdefault(f, {})[sw] = step_recs

freqs = sorted(by_f.keys())
fs = np.array(freqs, dtype=float)
within_stds, across_cal_stds, across_raw_stds = [], [], []
f_phi_mu, f_mag_mu, f_snr_mu = [], [], []
per_sweep_phi = {sw: {} for sw in range(5)}
per_sweep_raw = {sw: {} for sw in range(5)}

for f in freqs:
    sw_cal, sw_raw, mags, snrs = [], [], [], []
    for sw, recs in by_f[f].items():
        if len(recs) >= 2:
            within_stds.append(circ_stats([r["phi_sum"] for r in recs])[0])
        mu_c = circ_stats([r["phi_sum"] for r in recs])[2]
        mu_r = circ_stats([r["phi_ab"] for r in recs])[2]
        sw_cal.append(mu_c)
        sw_raw.append(mu_r)
        per_sweep_phi[sw][f] = mu_c
        per_sweep_raw[sw][f] = mu_r
        mags.extend([r["mag"] for r in recs])
        snrs.extend([r["snr"] for r in recs])
    if len(sw_cal) >= 2:
        across_cal_stds.append(circ_stats(sw_cal)[0])
        across_raw_stds.append(circ_stats(sw_raw)[0])
    f_phi_mu.append(circ_stats(sw_cal)[2])
    f_mag_mu.append(float(np.mean(mags)))
    f_snr_mu.append(float(np.mean(snrs)))

f_phi_mu = np.array(f_phi_mu)
f_mag_mu = np.array(f_mag_mu)
unw_phi = np.unwrap(f_phi_mu)
slope, intercept = np.polyfit(fs, unw_phi, 1)
resid_rad = unw_phi - (slope * fs + intercept)
resid_deg = np.degrees(resid_rad)
tau_1way_ns = -slope / (4 * np.pi) * 1000.0

# Plot 2: Phase calibration
fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.2), sharex=True)

ax = axes[0]
for sw in range(5):
    xs = sorted(per_sweep_raw[sw].keys())
    ys = [np.degrees(per_sweep_raw[sw][x]) for x in xs]
    ax.plot(xs, ys, "o", ms=3.5, alpha=0.65, label=f"Sweep {sw+1}" if sw < 3 else None)
ax.set_ylabel("Raw One-Way φ_AB (deg)")
ax.set_title(f"2.4 GHz ISM Stepped-Frequency Phase Calibration (2402–2482 MHz, 41 freqs, 5 independent retune sweeps)\n"
             f"Raw φ_AB across-sweep std = {np.median(across_raw_stds):.1f}° (scrambled)  →  Reciprocity Φ_sum std = {np.median(across_cal_stds):.2f}°")
ax.set_ylim(-190, 190)
ax.legend(loc="upper right", fontsize=8, ncol=3)

ax = axes[1]
for sw in range(5):
    xs = sorted(per_sweep_phi[sw].keys())
    # Align each sweep point to unwrapped mean for clean display
    ys = []
    for x in xs:
        idx = freqs.index(x)
        d = wrap_pi(per_sweep_phi[sw][x] - f_phi_mu[idx])
        ys.append(np.degrees(unw_phi[idx] + d))
    ax.plot(xs, ys, ".", ms=4.5, alpha=0.55)
ax.plot(fs, np.degrees(unw_phi), "k-", lw=1.6, label="Reciprocity mean Φ_sum(f)")
ax.plot(fs, np.degrees(slope * fs + intercept), "r--", lw=1.3,
        label=f"Linear fit (slope={slope:.4f} rad/MHz, τ_1way={tau_1way_ns:.2f} ns)")
ax.set_ylabel("Unwrapped Φ_sum (deg)")
ax.legend(loc="upper right", fontsize=8.5)

ax = axes[2]
ax.plot(fs, resid_deg, "o-", ms=4, lw=1.2, color="#1f77b4", label=f"Phase residual from linear (std={np.std(resid_deg):.2f}°, max={np.max(np.abs(resid_deg)):.1f}°)")
ax.axhline(0, color="k", lw=0.8)
ax.set_ylabel("Residual (deg)")
ax.set_xlabel("Carrier Frequency (MHz)")
ax.set_xlim(2400, 2484)
ax.legend(loc="upper right", fontsize=8.5)

plt.tight_layout()
plt.savefig(f"{RES_DIR}/ism_phase_calibration.png")
plt.close()


# ============================================================
# 3. IDFT RANGE PROFILE + 20 MHz CTF STITCHING + SYNTHETIC 2-TARGET
# ============================================================
N_zp = 4096
df_sfcw = 2e6
dt_bin = 1.0 / (N_zp * df_sfcw)  # delay bin in seconds (for 2-way delay / bistatic excess delay)
# Center delay axis around 0
tau_axis_ns = (np.arange(N_zp) - N_zp // 2) * dt_bin * 1e9
rb_axis_m = tau_axis_ns * 1e-9 * C0  # bistatic range = c * tau

def compute_profile(vec, center_to_peak=True):
    p = np.fft.ifft(vec, n=N_zp)
    mag = np.abs(p)
    pk = int(np.argmax(mag))
    if center_to_peak:
        mag = np.roll(mag, N_zp // 2 - pk)
        pk = N_zp // 2
    db = 20 * np.log10(mag / (np.max(mag) + 1e-12) + 1e-12)
    l = pk
    while l > 0 and db[l - 1] > -3.0: l -= 1
    r = pk
    while r < N_zp - 1 and db[r + 1] > -3.0: r += 1
    w_ns = (r - l) * dt_bin * 1e9
    w_m = w_ns * 1e-9 * C0
    mask = np.ones(N_zp, dtype=bool)
    excl = max(int((r - l) * 1.5), 25)
    mask[max(0, pk - excl):min(N_zp, pk + excl + 1)] = False
    pslr = float(np.max(db[mask]))
    return db, w_ns, w_m, pslr

# Real 82 MHz SFCW profiles
db_rect, w_rect_ns, w_rect_m, pslr_rect = compute_profile(np.exp(1j * f_phi_mu))
db_mag_rect, w_mr_ns, w_mr_m, pslr_mr = compute_profile(f_mag_mu * np.exp(1j * f_phi_mu))
db_hann, w_hann_ns, w_hann_m, pslr_hann = compute_profile(f_mag_mu * np.hanning(len(fs)) * np.exp(1j * f_phi_mu))
db_ideal, w_id_ns, w_id_m, pslr_id = compute_profile(np.exp(1j * (slope * fs + intercept)))

# Real 20 MHz single-band profile from CTF_A (at 2440 MHz or nearest available)
ctf_a_map = {}
for sw_obj in d2["ism_wb_20mhz_ctf"]:
    for st in sw_obj["steps"]:
        if st["ctf_a"]:
            ctf_a_map.setdefault(st["freq_mhz"], []).append(st["ctf_a"][-1]["bins"])

df_bins = np.array([(-256 + b * 8) * (40.0 / 1024.0) for b in range(64)])  # MHz, step 0.3125 MHz
valid_b = [b for b in range(64) if b != 32 and abs(df_bins[b]) <= 9.5]

# Direct-path-referenced CTF_A overlap check across all 31 freqs
ov_stds = []
stitched_grid = {}  # round(f_abs / 0.3125) -> list of complex normalized samples
for f in sorted(ctf_a_map.keys()):
    h = np.array([complex(r, im) for r, im in ctf_a_map[f][0]])
    # Direct-path complex sample = mean across valid bins (since tau_mean already aligned direct path to delay 0)
    dp = np.mean(h[valid_b])
    hn = h / dp
    for b in valid_b:
        f_abs = f + df_bins[b]
        key = round(f_abs * 3.2)  # 0.3125 MHz grid
        stitched_grid.setdefault(key, []).append(hn[b])
    if (f + 2) in ctf_a_map:
        h2 = np.array([complex(r, im) for r, im in ctf_a_map[f + 2][0]])
        h2n = h2 / np.mean(h2[valid_b])
        f1_abs = f + df_bins[valid_b]
        f2_abs = (f + 2) + df_bins[valid_b]
        ov_f = f1_abs[(f1_abs >= f2_abs[0]) & (f1_abs <= f2_abs[-1])]
        if len(ov_f) > 5:
            v1 = np.interp(ov_f, f1_abs, hn[valid_b].real) + 1j * np.interp(ov_f, f1_abs, hn[valid_b].imag)
            v2 = np.interp(ov_f, f2_abs, h2n[valid_b].real) + 1j * np.interp(ov_f, f2_abs, h2n[valid_b].imag)
            ov_stds.append(circ_stats(np.angle(v1 * np.conj(v2)))[0])

# Single 20 MHz LFM range profile (from real CTF_A at 2440 MHz)
f_ref20 = 2440 if 2440 in ctf_a_map else sorted(ctf_a_map.keys())[len(ctf_a_map)//2]
h20 = np.array([complex(r, im) for r, im in ctf_a_map[f_ref20][0]])
h20_valid = np.array([h20[b] if b in valid_b else 0.0 for b in range(64)])
N_zp20 = 4096
dt20 = 1.0 / (N_zp20 * 0.3125e6)
p20 = np.abs(np.fft.ifft(h20_valid, n=N_zp20))
p20 = np.roll(p20, N_zp20 // 2 - int(np.argmax(p20)))
db20 = 20 * np.log10(p20 / np.max(p20) + 1e-12)
tau20_ns = (np.arange(N_zp20) - N_zp20 // 2) * dt20 * 1e9
rb20_m = tau20_ns * 1e-9 * C0
pk20 = N_zp20 // 2
l20, r20 = pk20, pk20
while l20 > 0 and db20[l20 - 1] > -3.0: l20 -= 1
while r20 < N_zp20 - 1 and db20[r20 + 1] > -3.0: r20 += 1
w20_ns = (r20 - l20) * dt20 * 1e9
w20_m = w20_ns * 1e-9 * C0

# Stitched 82 MHz direct-path-referenced CTF_A range profile
k_min, k_max = min(stitched_grid.keys()), max(stitched_grid.keys())
stitched_vec = np.array([np.mean(stitched_grid[k]) if k in stitched_grid else 0.0 for k in range(k_min, k_max + 1)])
p_st = np.abs(np.fft.ifft(stitched_vec, n=N_zp20))
p_st = np.roll(p_st, N_zp20 // 2 - int(np.argmax(p_st)))
db_st = 20 * np.log10(p_st / np.max(p_st) + 1e-12)
l_st, r_st = pk20, pk20
while l_st > 0 and db_st[l_st - 1] > -3.0: l_st -= 1
while r_st < N_zp20 - 1 and db_st[r_st + 1] > -3.0: r_st += 1
w_st_ns = (r_st - l_st) * dt20 * 1e9
w_st_m = w_st_ns * 1e-9 * C0
mask_st = np.ones(N_zp20, dtype=bool)
excl_st = max(int((r_st - l_st) * 1.5), 15)
mask_st[max(0, pk20 - excl_st):min(N_zp20, pk20 + excl_st + 1)] = False
pslr_st = float(np.max(db_st[mask_st]))

# Synthetic two-target injection onto REAL measured phase residuals (Delta R_b = 5.5 m, amp = 0.7)
# Clearly labeled as synthetic injection!
delta_rb = 5.5  # meters bistatic excess range
delta_tau = delta_rb / C0  # 18.35 ns
# 82 MHz SFCW with real measured phase residual resid_rad:
z_2tgt_82 = (1.0 + 0.7 * np.exp(-1j * 2 * np.pi * (fs * 1e6) * delta_tau)) * np.exp(1j * resid_rad)
db_2tgt_82, _, _, _ = compute_profile(z_2tgt_82, center_to_peak=False)
# Roll so 0 delay is at center
db_2tgt_82 = np.roll(db_2tgt_82, N_zp // 2)
# 20 MHz single-band (real h20_valid normalized) + same 5.5 m target:
h20_norm = h20_valid / (np.mean(h20_valid[valid_b]) + 1e-12)
f20_hz = df_bins * 1e6
z_2tgt_20 = h20_norm * (1.0 + 0.7 * np.exp(-1j * 2 * np.pi * f20_hz * delta_tau))
p20_2 = np.abs(np.fft.ifft(z_2tgt_20, n=N_zp20))
db_2tgt_20 = 20 * np.log10(np.roll(p20_2, N_zp20 // 2) / np.max(p20_2) + 1e-12)

# Plot 3: Range Profiles
fig, axes = plt.subplots(2, 1, figsize=(10.5, 7.6))

ax = axes[0]
ax.plot(rb20_m, db20, color="#6c757d", ls="--", lw=1.4, label=f"Single 20 MHz LFM (measured, -3dB = {w20_m:.2f} m)")
ax.plot(rb_axis_m, db_rect, color="#1f77b4", lw=1.6, label=f"82 MHz Reciprocity SFCW Rect (-3dB = {w_rect_m:.2f} m, PSLR = {pslr_rect:.1f} dB)")
ax.plot(rb_axis_m, db_hann, color="#d62728", lw=1.5, label=f"82 MHz Reciprocity SFCW Hann (-3dB = {w_hann_m:.2f} m, PSLR = {pslr_hann:.1f} dB)")
ax.plot(rb20_m, db_st, color="#2ca02c", lw=1.2, alpha=0.85, label=f"82 MHz Direct-Path Stitched CTF (-3dB = {w_st_m:.2f} m, PSLR = {pslr_st:.1f} dB)")
ax.set_xlim(-30, 30)
ax.set_ylim(-35, 2)
ax.set_ylabel("Normalized Magnitude (dB)")
ax.set_xlabel("Relative Bistatic Range c·Δτ (m)")
ax.set_title("Measured Single-Path Range Profile: 20 MHz LFM vs 82 MHz ISM Stepped-Frequency")
ax.legend(loc="upper right", fontsize=8.3)

ax = axes[1]
ax.plot(rb20_m, db_2tgt_20, color="#6c757d", ls="--", lw=1.5, label="20 MHz LFM + synthetic +5.5 m echo (unresolvable single blob)")
ax.plot(rb_axis_m, db_2tgt_82, color="#1f77b4", lw=1.7, label="82 MHz SFCW (real phase error) + synthetic +5.5 m echo (0.7× amp)")
ax.axvline(0.0, color="k", ls=":", lw=1.0, alpha=0.6)
ax.axvline(delta_rb, color="#d62728", ls=":", lw=1.2, alpha=0.8, label=f"Injected second path at +{delta_rb} m")
ax.set_xlim(-15, 25)
ax.set_ylim(-30, 2)
ax.set_ylabel("Normalized Magnitude (dB)")
ax.set_xlabel("Relative Bistatic Range c·Δτ (m)")
ax.set_title("Synthetic Two-Target Separation Check (Injected onto Measured Phase Error Floor)")
ax.legend(loc="upper right", fontsize=8.5)

plt.tight_layout()
plt.savefig(f"{RES_DIR}/ism_range_profile.png")
plt.close()

summary = {
    "pll_lock": {
        "board_a_in_window_1mhz": "1840–2786 MHz (continuous, 946 MHz span)",
        "board_b_in_window_1mhz": "1847–2209 MHz and 2216–2791 MHz (6 MHz notch at 2210–2215 MHz)",
        "both_boards_continuous_direct_vco": "2216–2786 MHz (570 MHz)",
        "both_boards_divider_band": "1847–2209 MHz (362 MHz, 5/6 divider active)",
        "rf_verified_freqs_mhz": sorted(rf_verified.keys()),
        "rf_verified_details": rf_verified,
        "below_2210_rf_verified": False,
    },
    "ism_sfcw": {
        "freqs_covered": f"{len(freqs)}/41 (2402–2482 MHz, step 2 MHz, B=82 MHz)",
        "within_step_std_deg_median": round(float(np.median(within_stds)), 2),
        "raw_oneway_across_sweep_std_deg_median": round(float(np.median(across_raw_stds)), 2),
        "reciprocity_across_sweep_std_deg_median": round(float(np.median(across_cal_stds)), 2),
        "reciprocity_across_sweep_std_deg_mean": round(float(np.mean(across_cal_stds)), 2),
        "linear_fit_slope_rad_per_mhz": round(float(slope), 4),
        "effective_1way_group_delay_ns": round(float(tau_1way_ns), 2),
        "phase_residual_from_linear_std_deg": round(float(np.std(resid_deg)), 2),
        "phase_residual_from_linear_max_deg": round(float(np.max(np.abs(resid_deg))), 2),
        "idft_rect_3db_ns": round(w_rect_ns, 2),
        "idft_rect_3db_bistatic_m": round(w_rect_m, 2),
        "idft_rect_pslr_db": round(pslr_rect, 2),
        "idft_mag_rect_3db_bistatic_m": round(w_mr_m, 2),
        "idft_mag_rect_pslr_db": round(pslr_mr, 2),
        "idft_hann_3db_bistatic_m": round(w_hann_m, 2),
        "idft_hann_pslr_db": round(pslr_hann, 2),
        "idft_ideal_rect_3db_bistatic_m": round(w_id_m, 2),
        "idft_ideal_rect_pslr_db": round(pslr_id, 2),
    },
    "ism_wb_ctf": {
        "ctf_a_freqs_covered": f"{len(ctf_a_map)}/32 (2410–2472 MHz, 20 MHz LFM, total span 82 MHz)",
        "overlap_phase_residual_deg_median": round(float(np.median(ov_stds)), 2) if ov_stds else None,
        "overlap_pairs_count": len(ov_stds),
        "single_20mhz_3db_ns": round(w20_ns, 2),
        "single_20mhz_3db_bistatic_m": round(w20_m, 2),
        "stitched_82mhz_3db_ns": round(w_st_ns, 2),
        "stitched_82mhz_3db_bistatic_m": round(w_st_m, 2),
        "stitched_82mhz_pslr_db": round(pslr_st, 2),
    },
}

json.dump(summary, open(f"{RES_DIR}/summary_metrics.json", "w"), indent=2)
print(json.dumps(summary, indent=2))
