#!/usr/bin/env python3
"""Adaptive direct-path cancellation (ECA-style projection) on the stored static-room
bistatic capture. Works on the on-board pulse-compressed, direct-path-normalised and
host sub-sample-aligned range bins (400 frames x 64 bins, -16..+47)."""
import os, json, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = f"{ROOT}/direct_cancel"
RP = 16
PRF = 40.01
d = np.load(f"{ROOT}/results/live_capture.npz")
A = d["bins_ab_aligned"]
Nf, Nb = A.shape
t = np.arange(Nf) / PRF
bins = np.arange(-RP, Nb - RP)

# Known transmit waveform -> ideal pulse-compressed response (Hamming-tapered MF, as in firmware)
FS, N, BW = 40e6, 1024, 20e6
n = np.arange(N, dtype=float)
tx = np.exp(1j * np.pi * (BW / FS) * ((n ** 2) / N - n))
fr = np.fft.fftfreq(N, d=1 / FS)
w = np.zeros(N); m = np.abs(fr) <= BW / 2
w[m] = 0.54 + 0.46 * np.cos(np.pi * fr[m] / (BW / 2)); w[0] = 0
TXF = np.fft.fft(tx)
resp = np.fft.ifft(TXF * np.conj(TXF) * w)
q = np.roll(resp, -int(np.argmax(np.abs(resp)))); q /= q[0]
L = N * 64
I = np.fft.fft(q)
up = np.fft.ifft(np.concatenate([I[:N // 2], np.zeros(L - N), I[N // 2:]])) * 64
def ideal_pulse(dd):
    lags = bins - dd
    return up[np.round(lags * 64).astype(int) % L]

def rms_db(X):
    return 20 * np.log10(np.sqrt(np.mean(np.abs(X) ** 2, axis=0)) + 1e-15)

def eca(X, basis_range, fdops):
    cols = [(np.exp(1j * 2 * np.pi * fd * t)[:, None] * v[None, :]).ravel()
            for v in basis_range for fd in fdops]
    Bm = np.array(cols).T
    Q, R = np.linalg.qr(Bm)
    dg = np.abs(np.diag(R)); Q = Q[:, dg > 1e-8 * dg.max()]
    y = X.ravel(); y = y - Q @ (Q.conj().T @ y)
    return y.reshape(X.shape), Q.shape[1]

def perframe(X, basis_range):
    B = np.array(basis_range).T
    Q, _ = np.linalg.qr(B)
    return X - (X @ Q.conj()) @ Q.T

M = A - A.mean(0, keepdims=True)                      # existing slow-time mean subtraction (MTI)
B3 = [ideal_pulse(k) for k in range(-3, 4)]           # direct path + delayed copies, -3..+3 bins
SPUR = [13.2845, -13.285]                             # measured +-13.28 Hz quiet-room spur
E_spur, dof1 = eca(M, B3, [0.0] + SPUR)               # Doppler-selective ECA
E_pf = perframe(A, B3)                                # per-frame (all-Doppler) ECA

profiles = {"raw": A, "MTI": M, "ECA_spur": E_spur, "ECA_perframe": E_pf}
table = {}
for name, X in profiles.items():
    r = rms_db(X)
    table[name] = {int(k): round(float(r[RP + k]), 1) for k in range(-6, 11)}
    table[name]["median_+11..+47"] = round(float(np.median(r[RP + 11:])), 1)
    table[name]["median_-16..-7"] = round(float(np.median(r[:RP - 6])), 1)

# Synthetic echo checks (injected, NOT measured)
def echo_gain(dd, fd, level_db=-30.0):
    e = 10 ** (level_db / 20) * np.exp(1j * 2 * np.pi * fd * t)[:, None] * ideal_pulse(dd)[None, :]
    Ae = A + e
    Me = Ae - Ae.mean(0, keepdims=True)
    outs = {
        "MTI": Me - M,
        "ECA_spur": eca(Ae - Ae.mean(0, keepdims=True), B3, [0.0] + SPUR)[0] - E_spur,
        "ECA_perframe": perframe(Ae, B3) - E_pf,
    }
    return {k: round(float(20 * np.log10(abs(np.vdot(e, v) / np.vdot(e, e)) + 1e-20)), 1) for k, v in outs.items()}

synth = {}
for dd in [0.5, 1.0, 2.0, 3.0]:
    for fd in [0.0, 2.0, 5.0, 13.2845]:
        synth[f"delay_{dd}_bin__doppler_{fd}_Hz"] = echo_gain(dd, fd)

# Spur share of the MTI residual
F = np.fft.fft(M, axis=0) / Nf
f = np.fft.fftfreq(Nf, 1 / PRF)
band = np.abs(np.abs(f) - 13.2845) < 0.6
share = 10 * np.log10((np.abs(F[band]) ** 2).sum(0) / np.mean(np.abs(M) ** 2, axis=0))
spur_share = {int(k): round(float(share[RP + k]), 1) for k in range(-4, 7)}

res = {"dof_eca_spur": dof1, "rms_db_rel_direct": table, "synthetic_echo_retained_gain_db": synth,
       "spur_band_share_of_MTI_residual_db": spur_share}
with open(f"{OUT}/direct_cancel_metrics.json", "w") as fh:
    json.dump(res, fh, indent=2)
print(json.dumps(res, indent=1))

# ---------------- plot ----------------
fig, axs = plt.subplots(1, 2, figsize=(14, 5.6), dpi=150)
ax = axs[0]
styles = [("raw", "Raw range profile", "#7f7f7f", "-"),
          ("MTI", "Existing MTI (slow-time mean subtraction)", "#1f77b4", "-"),
          ("ECA_spur", "MTI + Doppler-selective ECA (delays -3..+3, Doppler 0 and +/-13.28 Hz)", "#2ca02c", "-"),
          ("ECA_perframe", "Per-frame ECA (all Doppler; removes nearby moving echoes)", "#d62728", "--")]
for key, lab, c, ls in styles:
    ax.plot(bins, rms_db(profiles[key]), label=lab, color=c, ls=ls, lw=1.5)
ax.axvline(0, color="k", ls=":", lw=0.8)
ax.set_xlim(-8, 16); ax.set_ylim(-85, 5)
ax.set_xlabel("Range bin relative to direct path (1 bin = 7.5 m bistatic)")
ax.set_ylabel("RMS over 400 frames (dB rel. direct-path peak)")
ax.set_title("(a) Static-room residual near the direct path")
ax.grid(True, alpha=0.3); ax.legend(fontsize=7.5, loc="lower left")

ax = axs[1]
fd_grid = np.linspace(-20, 20, 161)
dds = [1.0, 2.0]
for dd, ls in zip(dds, ["-", "--"]):
    for key, lab, c, _ in styles[1:]:
        g = [echo_gain(dd, fd)[key] for fd in fd_grid]
        ax.plot(fd_grid, g, ls=ls, color=c, lw=1.3, label=f"{lab.split(' (')[0]}, echo delay +{dd:g} bin")
for s in SPUR:
    ax.axvline(s, color="#2ca02c", ls=":", lw=0.8)
ax.set_ylim(-60, 5)
ax.set_xlabel("Doppler of injected SYNTHETIC echo (Hz)")
ax.set_ylabel("Retained echo gain (dB; 0 = kept, -60 = removed)")
ax.set_title("(b) Synthetic -30 dB echo: what each method keeps")
ax.grid(True, alpha=0.3); ax.legend(fontsize=7, loc="lower right")
fig.suptitle("ESP32-S3 bistatic radar: adaptive direct-path cancellation on stored static-room capture (2480 MHz, 20 MHz LFM)", fontsize=11, fontweight="bold")
plt.tight_layout()
pth = f"{OUT}/direct_cancel_comparison.png"
plt.savefig(pth); print("SAVED", pth)
