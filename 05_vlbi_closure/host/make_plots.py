#!/usr/bin/env python3
import json, math, pathlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FS = 40e6; F_CPU = 240e6; F_RF = 2480e6
RES_DIR = pathlib.Path(__file__).resolve().parent.parent / "results"
OUT_DIR = RES_DIR / "plots"
OUT_DIR.mkdir(parents=True, exist_ok=True)

def wrap_pi(x): return (x + np.pi) % (2*np.pi) - np.pi

def decode_iq(words):
    w = np.asarray(words, dtype=np.uint32)
    q = ((w & 0x3FF).astype(np.int32) << 22) >> 22
    i = (((w >> 10) & 0x3FF).astype(np.int32) << 22) >> 22
    z = i.astype(np.float64) + 1j * q.astype(np.float64)
    return z - np.mean(z)

def unwrap_clean(T, phi_raw, pD, T0):
    phi_D = -2.0 * np.pi * F_RF * 1e-9 * (np.polyval(pD, T - T0) - np.polyval(pD, 0.0))
    pr = wrap_pi(phi_raw - phi_D)
    dt = np.diff(T)
    adj = dt < 0.06
    best_f, best_c = 0.0, 1e18
    for f in np.linspace(-15.0, 15.0, 301):
        d = wrap_pi(np.diff(pr) - 2*np.pi*f*dt)
        c = np.sum(d[adj]**2)
        if c < best_c: best_c, best_f = c, f
    pr2 = wrap_pi(pr - 2*np.pi*best_f*(T - T0))
    out = np.zeros_like(pr2)
    out[0] = pr2[0]
    rate = 0.0
    for i in range(1, len(T)):
        dti = T[i] - T[i-1]
        pred = out[i-1] + rate * dti
        out[i] = pred + wrap_pi(pr2[i] - pred)
        if dti < 0.06:
            rate = 0.5 * rate + 0.5 * ((out[i] - out[i-1]) / dti)
    return out + 2*np.pi*best_f*(T - T0) + phi_D

def process_trial(fname):
    d = json.loads((RES_DIR / fname).read_text())
    cfg = d["config"]
    slot_s = cfg["slot_ms"] * 1e-3
    sf_s = 3.0 * slot_s
    boards = d["boards"]
    rec = {n: {r["sf"]: r for r in boards[n]["records"]} for n in ("A", "B", "C")}
    first_B = min((r["sf"] for r in boards["A"]["records"] if r["rx"][0]["ok"]), default=5)
    first_C = min((r["sf"] for r in boards["A"]["records"] if r["rx"][1]["ok"]), default=5)
    off = {"A": 0, "B": first_B - 5, "C": first_C - 5}

    def get_rx(b, sf_A, slot):
        r = rec[b].get(sf_A - off[b])
        if not r: return None
        for x in r["rx"]:
            if x["slot"] == slot and x["ok"]: return x
        return None

    bl_info = {}
    for bl, (bi, bj, slot) in [("BC", ("B","C",0)), ("CA", ("C","A",1)), ("AB", ("A","B",2))]:
        rows = []
        for sf_A in range(5 + max(off["B"], off["C"]), cfg["n_sf"]):
            xi, xj = get_rx(bi, sf_A, slot), get_rx(bj, sf_A, slot)
            if not xi or not xj: continue
            ti_ns = (xi["t0"] + 6.0 * xi["n_true"]) / 0.24
            tj_ns = (xj["t0"] + 6.0 * xj["n_true"]) / 0.24
            T_s = sf_A * sf_s + slot * slot_s
            rows.append({"sf": sf_A, "T_s": T_s, "D_ns": ti_ns - tj_ns, "dphi": wrap_pi(xi["phi0"] - xj["phi0"]),
                         "dcfo": xi["cfo_hz"] - xj["cfo_hz"], "align_us": (xi["n_true"] - xj["n_true"]) / 40.0})
        T = np.array([r["T_s"] for r in rows]); D = np.array([r["D_ns"] for r in rows])
        sl_init = -np.median([r["dcfo"] for r in rows]) / F_RF * 1e9
        good = np.abs((D - sl_init*T) - np.median(D - sl_init*T)) < 50.0
        rows = [r for r, g in zip(rows, good) if g]
        T = np.array([r["T_s"] for r in rows]); D = np.array([r["D_ns"] for r in rows]); phi = np.array([r["dphi"] for r in rows])
        T0 = T[0]
        pD = np.polyfit(T - T0, D, 3)
        inl = np.abs(D - np.polyval(pD, T - T0)) < 5.0
        pD = np.polyfit(T[inl] - T0, D[inl], 3)
        phi_unw = unwrap_clean(T, phi, pD, T0)
        bl_info[bl] = {
            "T": T, "D": D, "D_res": D - np.polyval(pD, T - T0), "phi_unw": phi_unw, "pD": pD, "T0": T0,
            "inl": inl, "by_sf": {r["sf"]: (r["T_s"], r["D_ns"], pu) for r, pu in zip(rows, phi_unw)},
            "cfo_inst": np.diff(phi_unw) / (2 * np.pi * np.diff(T)),
            "T_mid": 0.5 * (T[:-1] + T[1:]),
        }

    sfs_cl, cl_D, cl_P = [], [], []
    for sf in range(6, cfg["n_sf"] - 1):
        if sf in bl_info["CA"]["by_sf"] and sf in bl_info["BC"]["by_sf"] and (sf+1) in bl_info["BC"]["by_sf"] and (sf-1) in bl_info["AB"]["by_sf"] and sf in bl_info["AB"]["by_sf"]:
            _, D_bc0, P_bc0 = bl_info["BC"]["by_sf"][sf]
            _, D_bc1, P_bc1 = bl_info["BC"]["by_sf"][sf+1]
            T_ca, D_ca, P_ca = bl_info["CA"]["by_sf"][sf]
            _, D_abm, P_abm = bl_info["AB"]["by_sf"][sf-1]
            _, D_ab0, P_ab0 = bl_info["AB"]["by_sf"][sf]
            sfs_cl.append(T_ca)
            cl_D.append((2/3)*D_bc0 + (1/3)*D_bc1 + D_ca + (1/3)*D_abm + (2/3)*D_ab0)
            cl_P.append(wrap_pi((2/3)*P_bc0 + (1/3)*P_bc1 + P_ca + (1/3)*P_abm + (2/3)*P_ab0))
    return d, bl_info, np.array(sfs_cl), np.array(cl_D), np.array(cl_P)

# --- FIGURE 1: Direct Raw I/Q VLBI Cross-Correlation on Trial 2 (sf=25) ---
d2, bl2, t2, clD2, clP2 = process_trial("vlbi_trial2.json")
fig, axes = plt.subplots(1, 3, figsize=(13.5, 4.0), dpi=160)
pairs = [
    ("BC", "Baseline BC (TX=A, RX=B & C)", "B", "0", "C", "0", -7283.8),
    ("CA", "Baseline CA (TX=B, RX=C & A)", "C", "1", "A", "0", +5434.2),
    ("AB", "Baseline AB (TX=C, RX=A & B)", "A", "1", "B", "1", +1659.3),
]
colors = {"BC": "#1f77b4", "CA": "#2ca02c", "AB": "#d62728"}
for ax, (bl, title, bi, di, bj, dj, df) in zip(axes, pairs):
    xi = decode_iq(d2["dumps"][bi][di]["words"])
    xj = decode_iq(d2["dumps"][bj][dj]["words"])
    N = min(len(xi), len(xj))
    t = np.arange(N) / FS
    xi_d = xi[:N] * np.exp(-1j * 2 * np.pi * df * t)
    M = 4096
    R = np.fft.ifft(np.fft.fft(xi_d, M) * np.conj(np.fft.fft(xj[:N], M)))
    norm = math.sqrt(np.sum(np.abs(xi[:N])**2) * np.sum(np.abs(xj[:N])**2))
    rho_arr = np.abs(R) / norm
    lags = np.fft.fftfreq(M, d=1.0/M)
    # Shift to [-256, +256] samples
    order = np.argsort(lags)
    lags_s, rho_s = lags[order], rho_arr[order]
    mask = np.abs(lags_s) <= 120
    pk = np.argmax(rho_s[mask])
    pk_lag = lags_s[mask][pk]
    pk_rho = rho_s[mask][pk]
    ax.plot(lags_s[mask] * 25.0, 20*np.log10(rho_s[mask] + 1e-6), color=colors[bl], lw=1.3)
    ax.axvline(pk_lag * 25.0, color="gray", ls="--", lw=0.8)
    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.set_xlabel("Relative Lag (ns)")
    ax.set_ylabel("Normalized |R(tau)| (dB)")
    ax.set_ylim(-45, 3)
    ax.grid(True, alpha=0.3)
    ax.text(0.04, 0.90, f"rho = {pk_rho:.4f}\nlag = {pk_lag:+.2f} samp\ndf = {df:+.0f} Hz",
            transform=ax.transAxes, fontsize=8.5, va="top",
            bbox=dict(boxstyle="round,pad=0.3", fc="white", alpha=0.85))
fig.suptitle("Three-Board VLBI Direct Raw I/Q Cross-Correlation (Trial 2, sf=25, 2480 MHz, 20 MHz LFM)", fontsize=11.5, fontweight="bold")
fig.tight_layout()
fig.savefig(OUT_DIR / "fig1_vlbi_raw_xcorr.png")
plt.close(fig)

# --- FIGURE 2: Baseline Delay Residuals & Instantaneous CFO Thermal Drift (Trial 2) ---
fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), dpi=160, sharex=True)
for bl in ("BC", "CA", "AB"):
    b = bl2[bl]
    inl = b["inl"]
    ax1.plot(b["T"][inl], b["D_res"][inl], "o-", ms=3.5, lw=1.1, label=f"{bl} (RMS={np.std(b['D_res'][inl]):.2f} ns)", color=colors[bl])
    # Instantaneous CFO from adjacent pairs only
    adj = np.diff(b["T"]) < 0.06
    cfo_adj = b["cfo_inst"][adj]
    ax2.plot(b["T_mid"][adj], cfo_adj - np.mean(cfo_adj), "o-", ms=3.0, lw=1.1,
             label=f"{bl} (mean={np.mean(cfo_adj):+.1f} Hz)", color=colors[bl])
ax1.set_ylabel("Delay Residual (ns)")
ax1.set_title("Trial 2: Per-Baseline Delay Tracking Residuals & Instantaneous Crystal CFO Drift", fontsize=11, fontweight="bold")
ax1.legend(loc="upper right", fontsize=9)
ax1.grid(True, alpha=0.3)
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Instantaneous CFO - Mean (Hz)")
ax2.legend(loc="upper right", fontsize=9)
ax2.grid(True, alpha=0.3)
fig.tight_layout()
fig.savefig(OUT_DIR / "fig2_baseline_tracking.png")
plt.close(fig)

# --- FIGURE 3: Closure Delay & Closure Phase Time Series + Repeatability ---
_, _, t3, clD3, clP3 = process_trial("vlbi_trial3.json")
_, _, t1, clD1, clP1 = process_trial("vlbi_trial1.json")

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.5, 6.2), dpi=160, sharex=True)
in2 = np.abs(clD2 - np.median(clD2)) < 4.0
in3 = np.abs(clD3 - np.median(clD3)) < 4.0
in1 = np.abs(clD1 - np.median(clD1)) < 4.0

ax1.axhline(0.0, color="black", ls=":", lw=1.0, label="Ideal 0 ns")
ax1.plot(t2[in2], clD2[in2], "o-", ms=4, lw=1.2, color="#1f77b4", label=f"Trial 2: {np.mean(clD2[in2]):+.2f} +/- {np.std(clD2[in2]):.2f} ns")
ax1.plot(t3[in3], clD3[in3], "s-", ms=4, lw=1.2, color="#2ca02c", label=f"Trial 3: {np.mean(clD3[in3]):+.2f} +/- {np.std(clD3[in3]):.2f} ns")
ax1.plot(t1[in1], clD1[in1], "^-", ms=3.5, lw=1.0, alpha=0.7, color="#ff7f0e", label=f"Trial 1 (mod6/mod3 step): {np.mean(clD1[in1]):+.2f} +/- {np.std(clD1[in1]):.2f} ns")
ax1.scatter([25*0.045 + 0.015], [2.746], marker="*", s=140, color="red", zorder=5, label="Trial 2 Direct Raw I/Q Xcorr: +2.75 ns")
ax1.set_ylabel("Closure Delay (ns)")
ax1.set_title("Three-Board VLBI Closure Delay & Closure Phase Repeatability (2480 MHz, tr_retune=0)", fontsize=11, fontweight="bold")
ax1.legend(loc="best", fontsize=8.5, ncol=2)
ax1.grid(True, alpha=0.3)

ax2.axhline(0.0, color="black", ls=":", lw=1.0, label="Ideal 0 deg")
ax2.plot(t2[in2], np.degrees(clP2[in2]), "o-", ms=4, lw=1.2, color="#1f77b4",
         label=f"Trial 2: {math.degrees(np.angle(np.mean(np.exp(1j*clP2[in2])))):+.1f} +/- {math.degrees(np.std(wrap_pi(clP2[in2] - np.angle(np.mean(np.exp(1j*clP2[in2])))))):.1f} deg")
ax2.plot(t3[in3], np.degrees(clP3[in3]), "s-", ms=4, lw=1.2, color="#2ca02c",
         label=f"Trial 3: {math.degrees(np.angle(np.mean(np.exp(1j*clP3[in3])))):+.1f} +/- {math.degrees(np.std(wrap_pi(clP3[in3] - np.angle(np.mean(np.exp(1j*clP3[in3])))))):.1f} deg")
ax2.scatter([25*0.045 + 0.015], [-29.32], marker="*", s=140, color="red", zorder=5, label="Trial 2 Direct Raw I/Q Xcorr: -29.3 deg")
ax2.set_xlabel("Time (s)")
ax2.set_ylabel("Closure Phase (deg)")
ax2.set_ylim(-60, 30)
ax2.legend(loc="best", fontsize=8.5)
ax2.grid(True, alpha=0.3)

fig.tight_layout()
fig.savefig(OUT_DIR / "fig3_closure_summary.png")