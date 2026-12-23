#!/usr/bin/env python3
import json, math, pathlib
import numpy as np

FS = 40e6
F_CPU = 240e6
F_RF = 2480e6

def decode_iq(words):
    w = np.asarray(words, dtype=np.uint32)
    # Q in bits 9:0, I in bits 19:10 (10-bit signed)
    q = ((w & 0x3FF).astype(np.int32) << 22) >> 22
    i = (((w >> 10) & 0x3FF).astype(np.int32) << 22) >> 22
    z = i.astype(np.float64) + 1j * q.astype(np.float64)
    z -= np.mean(z)
    return z

def wrap_pi(x):
    return (x + np.pi) % (2.0 * np.pi) - np.pi

def direct_vlbi_xcorr(dump_i, dump_j, cfo_ij_est):
    """Direct raw I/Q VLBI cross-correlation between two simultaneous RX captures.
    Signal i arrives at local time t_i = t0_i + 6*(slice_off_i + n).
    Signal j arrives at local time t_j = t0_j + 6*(slice_off_j + n).
    Note: raw I/Q is 2048 samples = 2 full 1024-sample LFM periods.
    """
    xi = decode_iq(dump_i["words"])
    xj = decode_iq(dump_j["words"])
    N = min(len(xi), len(xj))
    xi, xj = xi[:N], xj[:N]
    t = np.arange(N) / FS

    # Fine fringe-rate (CFO) search around cfo_ij_est (+/- 500 Hz)
    # Note: xi has carrier exp(j 2pi (f_tx - f_i) t), xj has exp(j 2pi (f_tx - f_j) t)
    # So xi * conj(xj) has beat frequency (f_j - f_i) = cfo_ij_est!
    # Let's check both signs of cfo_ij_est and pick the higher peak!
    best = None
    for sign in (+1.0, -1.0):
        f_grid = np.linspace(sign * cfo_ij_est - 600.0, sign * cfo_ij_est + 600.0, 25)
        for df in f_grid:
            xi_d = xi * np.exp(-1j * 2.0 * np.pi * df * t)
            # Circular correlation over 1024-sample LFM period (averaged over 2 periods)
            # Use full linear cross-correlation via zero-padded FFT
            M = 4096
            R = np.fft.ifft(np.fft.fft(xi_d, M) * np.conj(np.fft.fft(xj, M)))
            # Look within +/- 512 lags (within 1 LFM period)
            lags = np.fft.fftfreq(M, d=1.0/M).astype(int)
            mask = np.abs(lags) <= 512
            mag = np.abs(R)
            pk_idx = np.argmax(np.where(mask, mag, -1.0))
            pk_val = mag[pk_idx]
            if best is None or pk_val > best["pk_val"]:
                best = {"pk_val": pk_val, "df": df, "R": R, "pk_idx": pk_idx, "lag": int(lags[pk_idx]), "M": M}

    # Refine df around best["df"]
    f_fine = np.linspace(best["df"] - 80.0, best["df"] + 80.0, 33)
    for df in f_fine:
        xi_d = xi * np.exp(-1j * 2.0 * np.pi * df * t)
        M = 4096
        R = np.fft.ifft(np.fft.fft(xi_d, M) * np.conj(np.fft.fft(xj, M)))
        lags = np.fft.fftfreq(M, d=1.0/M).astype(int)
        mask = np.abs(lags) <= 512
        mag = np.abs(R)
        pk_idx = np.argmax(np.where(mask, mag, -1.0))
        if mag[pk_idx] > best["pk_val"]:
            best = {"pk_val": mag[pk_idx], "df": df, "R": R, "pk_idx": pk_idx, "lag": int(lags[pk_idx]), "M": M}

    R = best["R"]
    pk = best["pk_idx"]
    M = best["M"]
    # Parabolic sub-sample lag interpolation on log magnitude
    lm = math.log(abs(R[(pk - 1) % M]) + 1e-12)
    l0 = math.log(abs(R[pk]) + 1e-12)
    lp = math.log(abs(R[(pk + 1) % M]) + 1e-12)
    den = lm - 2.0 * l0 + lp
    delta = 0.5 * (lm - lp) / den if abs(den) > 1e-9 else 0.0
    delta = max(-0.5, min(0.5, delta))
    lag_sub = best["lag"] + delta

    # Normalized correlation coefficient rho
    norm = math.sqrt(np.sum(np.abs(xi)**2) * np.sum(np.abs(xj)**2))
    rho = best["pk_val"] / norm if norm > 0 else 0.0

    # Correlation SNR (peak power vs off-peak noise floor)
    mag2 = np.abs(R)**2
    # Exclude +/- 20 bins around pk and around periodic LFM echoes (+/- 1024)
    lags = np.fft.fftfreq(M, d=1.0/M).astype(int)
    noise_mask = np.ones(M, dtype=bool)
    for echo in (-1024, 0, 1024):
        noise_mask &= (np.abs(lags - (best["lag"] + echo)) > 24)
    nf = np.mean(mag2[noise_mask])
    snr_db = 10.0 * math.log10(mag2[pk] / (nf + 1e-18))

    # Differential arrival time:
    # R[lag] = sum_n xi[n] * conj(xj[n - lag]) peaks when xi[n] aligns with xj[n - lag],
    # i.e. sample n_i = n in xi corresponds to sample n_j = n - lag in xj,
    # so n_i - n_j = lag_sub!
    # Therefore t_arr_i - t_arr_j = (t0_i + 6*(slice_off_i + lag_sub) - t0_j - 6*slice_off_j) / 0.24 ns
    mi, mj = dump_i["meta"], dump_j["meta"]
    dt_cyc = (mi["t0"] - mj["t0"]) + 6.0 * (mi["slice_off"] - mj["slice_off"] + lag_sub)
    dt_ns = dt_cyc / (F_CPU * 1e-9)
    phi_xcorr = float(np.angle(R[pk]))

    return {
        "rho": float(rho),
        "snr_db": float(snr_db),
        "lag_samples": float(lag_sub),
        "df_hz": float(best["df"]),
        "dt_ns": float(dt_ns),
        "phi_rad": phi_xcorr,
    }

def analyze_trial(path):
    d = json.loads(pathlib.Path(path).read_text())
    cfg = d["config"]
    slot_s = cfg["slot_ms"] * 1e-3
    sf_s = 3.0 * slot_s
    boards = d["boards"]

    # Index records by sf for each board
    rec_by_sf = {}
    for name in ("A", "B", "C"):
        rec_by_sf[name] = {r["sf"]: r for r in boards[name]["records"]}

    # Determine superframe offset of B and C relative to A
    first_A_rx_B = min((r["sf"] for r in boards["A"]["records"] if r["rx"][0]["ok"]), default=None)
    first_A_rx_C = min((r["sf"] for r in boards["A"]["records"] if r["rx"][1]["ok"]), default=None)
    off_B = (first_A_rx_B - 5) if first_A_rx_B is not None else 0
    off_C = (first_A_rx_C - 5) if first_A_rx_C is not None else 0

    def get_rx(board, sf_A, slot_wanted):
        sf_local = sf_A - (0 if board == "A" else (off_B if board == "B" else off_C))
        r = rec_by_sf[board].get(sf_local)
        if not r:
            return None
        for x in r["rx"]:
            if x["slot"] == slot_wanted and x["ok"]:
                return x
        return None

    # Build the 3 baselines:
    # BC: TX=A (slot 0), RX=B & C -> D_BC = t_B - t_C, Phi_BC = phi_B - phi_C
    # CA: TX=B (slot 1), RX=C & A -> D_CA = t_C - t_A, Phi_CA = phi_C - phi_A
    # AB: TX=C (slot 2), RX=A & B -> D_AB = t_A - t_B, Phi_AB = phi_A - phi_B
    baselines = {
        "BC": ("B", "C", 0),
        "CA": ("C", "A", 1),
        "AB": ("A", "B", 2),
    }

    bl_data = {}
    for bl, (bi, bj, slot) in baselines.items():
        rows = []
        for sf_A in range(5 + max(off_B, off_C), cfg["n_sf"]):
            xi = get_rx(bi, sf_A, slot)
            xj = get_rx(bj, sf_A, slot)
            if not xi or not xj:
                continue
            ti_ns = (xi["t0"] + 6.0 * xi["n_true"]) / (F_CPU * 1e-9)
            tj_ns = (xj["t0"] + 6.0 * xj["n_true"]) / (F_CPU * 1e-9)
            D_ns = ti_ns - tj_ns
            T_s = sf_A * sf_s + slot * slot_s
            # Align error: difference in burst arrival position inside each RX window
            align_us = (xi["n_true"] - xj["n_true"]) / (FS * 1e-6)
            # Differential CFO: xi has f_tx - f_i, xj has f_tx - f_j -> xi - xj = f_j - f_i
            dcfo_hz = xi["cfo_hz"] - xj["cfo_hz"]
            dphi = wrap_pi(xi["phi0"] - xj["phi0"])
            rows.append({
                "sf": sf_A, "T_s": T_s, "D_ns": D_ns, "dphi": dphi,
                "dcfo_hz": dcfo_hz, "align_us": align_us,
                "snr_i": xi["snr_db"], "snr_j": xj["snr_db"],
                "t0i_mod3": xi["t0"] % 3, "t0j_mod3": xj["t0"] % 3,
            })
        bl_data[bl] = rows

    # Fit linear delay slope (clock rate difference!) for each baseline
    fits = {}
    for bl, rows in bl_data.items():
        T = np.array([r["T_s"] for r in rows])
        D = np.array([r["D_ns"] for r in rows])
        # Robust linear fit (remove any > 5 ns outliers from 12.5 ns mod3 if any)
        slope, intercept = np.polyfit(T, D, 1)  # slope in ns/s = ppb!
        resid = D - (slope * T + intercept)
        # Check if 12.5 ns quantization exists
        cfo_from_slope = -F_RF * (slope * 1e-9)  # wait: check sign!
        # If D = t_i - t_j = (eps_i - eps_j)*T + const, then slope = (eps_i - eps_j)*1e9.
        # In phi_i - phi_j: phi_i ~ 2pi*(f_tx - f_i)*T, so phi_i - phi_j ~ 2pi*(f_j - f_i)*T = -2pi*F_RF*(eps_i - eps_j)*T!
        dcfo_meas = float(np.median([r["dcfo_hz"] for r in rows]))

        # Unwrap phase using cfo_from_slope (sub-Hz accurate!)
        dphi = np.array([r["dphi"] for r in rows])
        T0 = T[0]
        # Residual phase after removing linear CFO ramp
        phi_res = wrap_pi(dphi - 2.0 * np.pi * cfo_from_slope * (T - T0))
        phi_res_unw = np.unwrap(phi_res)
        # Fine slope on residual phase (Hz)
        r_slope, r_int = np.polyfit(T - T0, phi_res_unw, 1)
        cfo_exact = cfo_from_slope + r_slope / (2.0 * np.pi)
        phi_detrend = phi_res_unw - (r_slope * (T - T0) + r_int)

        fits[bl] = {
            "n": len(rows),
            "slope_ns_per_s": float(slope),
            "intercept_ns": float(intercept),
            "delay_resid_rms_ns": float(np.std(resid)),
            "cfo_from_delay_hz": float(cfo_from_slope),
            "cfo_from_burst_hz": dcfo_meas,
            "cfo_exact_hz": float(cfo_exact),
            "phi_resid_rms_rad": float(np.std(phi_detrend)),
            "phi_resid_rms_deg": float(np.degrees(np.std(phi_detrend))),
            "align_mean_us": float(np.mean([r["align_us"] for r in rows])),
            "align_std_us": float(np.std([r["align_us"] for r in rows])),
            "snr_min_db": float(min(min(r["snr_i"], r["snr_j"]) for r in rows)),
            "snr_mean_db": float(np.mean([0.5*(r["snr_i"]+r["snr_j"]) for r in rows])),
            "T0": float(T0),
            "r_int": float(r_int),
            "t0i_mod3_set": sorted(set(r["t0i_mod3"] for r in rows)),
            "t0j_mod3_set": sorted(set(r["t0j_mod3"] for r in rows)),
        }

    # Compute per-superframe closure delay and closure phase interpolated to common T_ref = T_slot1(sf)
    by_sf = {bl: {r["sf"]: r for r in rows} for bl, rows in bl_data.items()}
    common_sfs = sorted(set(by_sf["BC"]) & set(by_sf["CA"]) & set(by_sf["AB"]))
    closure_D = []
    closure_phi = []
    for sf in common_sfs:
        rBC, rCA, rAB = by_sf["BC"][sf], by_sf["CA"][sf], by_sf["AB"][sf]
        T_ref = rCA["T_s"]  # Slot 1 midpoint!
        # Delay interpolated to T_ref
        D_BC_ref = rBC["D_ns"] + fits["BC"]["slope_ns_per_s"] * (T_ref - rBC["T_s"])
        D_CA_ref = rCA["D_ns"]
        D_AB_ref = rAB["D_ns"] + fits["AB"]["slope_ns_per_s"] * (T_ref - rAB["T_s"])
        closure_D.append(D_BC_ref + D_CA_ref + D_AB_ref)

        # Phase interpolated to T_ref using exact CFO
        pBC_ref = rBC["dphi"] + 2.0 * np.pi * fits["BC"]["cfo_exact_hz"] * (T_ref - rBC["T_s"])
        pCA_ref = rCA["dphi"]
        pAB_ref = rAB["dphi"] + 2.0 * np.pi * fits["AB"]["cfo_exact_hz"] * (T_ref - rAB["T_s"])
        closure_phi.append(wrap_pi(pBC_ref + pCA_ref + pAB_ref))

    closure_D = np.array(closure_D)
    closure_phi = np.array(closure_phi)
    # Circular mean of closure phase
    cphi_mean = float(np.angle(np.mean(np.exp(1j * closure_phi))))
    cphi_diff = wrap_pi(closure_phi - cphi_mean)
    cphi_std = float(np.std(cphi_diff))

    # Direct raw I/Q VLBI cross-correlation on dumped superframe (if all 6 dumps present)
    dumps = d.get("dumps", {})
    xcorr_res = {}
    # Mapping:
    # BC (slot 0): B dump 0, C dump 0
    # CA (slot 1): C dump 1, A dump 0
    # AB (slot 2): A dump 1, B dump 1
    dump_pairs = {
        "BC": ("B", "0", "C", "0"),
        "CA": ("C", "1", "A", "0"),
        "AB": ("A", "1", "B", "1"),
    }
    for bl, (bi, di, bj, dj) in dump_pairs.items():
        if di in dumps.get(bi, {}) and dj in dumps.get(bj, {}):
            xcorr_res[bl] = direct_vlbi_xcorr(dumps[bi][di], dumps[bj][dj], fits[bl]["cfo_exact_hz"])

    xcorr_closure = None
    if len(xcorr_res) == 3:
        # Interpolate xcorr delays & phases to common T_ref (slot 1 of dump_sf)
        d_sf = cfg["dump_sf"]
        D_cl_xc = (
            (xcorr_res["BC"]["dt_ns"] + fits["BC"]["slope_ns_per_s"] * (+slot_s)) +
            xcorr_res["CA"]["dt_ns"] +
            (xcorr_res["AB"]["dt_ns"] + fits["AB"]["slope_ns_per_s"] * (-slot_s))
        )
        P_cl_xc = wrap_pi(
            (xcorr_res["BC"]["phi_rad"] + 2.0 * np.pi * fits["BC"]["cfo_exact_hz"] * (+slot_s)) +
            xcorr_res["CA"]["phi_rad"] +
            (xcorr_res["AB"]["phi_rad"] + 2.0 * np.pi * fits["AB"]["cfo_exact_hz"] * (-slot_s))
        )
        xcorr_closure = {
            "closure_delay_ns": float(D_cl_xc),
            "closure_phase_rad": float(P_cl_xc),
            "closure_phase_deg": float(math.degrees(P_cl_xc)),
        }

    return {
        "file": pathlib.Path(path).name,
        "offsets": {"B": off_B, "C": off_C},
        "n_common_sf": len(common_sfs),
        "fits": fits,
        "closure_delay_mean_ns": float(np.mean(closure_D)),
        "closure_delay_std_ns": float(np.std(closure_D)),
        "closure_phase_mean_rad": cphi_mean,
        "closure_phase_mean_deg": float(math.degrees(cphi_mean)),
        "closure_phase_std_rad": cphi_std,
        "closure_phase_std_deg": float(math.degrees(cphi_std)),
        "cfo_closure_hz": float(fits["BC"]["cfo_exact_hz"] + fits["CA"]["cfo_exact_hz"] + fits["AB"]["cfo_exact_hz"]),
        "slope_closure_ns_per_s": float(fits["BC"]["slope_ns_per_s"] + fits["CA"]["slope_ns_per_s"] + fits["AB"]["slope_ns_per_s"]),
        "xcorr": xcorr_res,
        "xcorr_closure": xcorr_closure,
    }

for fname in ("vlbi_trial1.json", "vlbi_trial2.json", "vlbi_trial3.json", "trial_tg8.json"):
    p = pathlib.Path(__file__).resolve().parent.parent / "results" / fname
    if not p.exists(): continue
    r = analyze_trial(p)
    print(f"================ {r['file']} (common_sf={r['n_common_sf']}, off={r['offsets']}) ================")
    for bl in ("BC", "CA", "AB"):
        f = r["fits"][bl]
        print(f"  [{bl}] n={f['n']:2d} slope={f['slope_ns_per_s']:+8.2f} ns/s (rms={f['delay_resid_rms_ns']:.3f} ns) | "
              f"CFO_exact={f['cfo_exact_hz']:+8.2f} Hz (burst={f['cfo_from_burst_hz']:+7.1f}) | "
              f"phi_rms={f['phi_resid_rms_deg']:.2f} deg | align={f['align_mean_us']:+.2f}+/-{f['align_std_us']:.2f} us | "
              f"mod3={f['t0i_mod3_set']}/{f['t0j_mod3_set']}")
    print(f"  >> CLOSURE DELAY : {r['closure_delay_mean_ns']:+.3f} +/- {r['closure_delay_std_ns']:.3f} ns  (slope closure={r['slope_closure_ns_per_s']:+.4f} ns/s)")
    print(f"  >> CLOSURE PHASE : {r['closure_phase_mean_deg']:+.2f} +/- {r['closure_phase_std_deg']:.2f} deg ({r['closure_phase_mean_rad']:+.4f} +/- {r['closure_phase_std_rad']:.4f} rad)  (CFO closure={r['cfo_closure_hz']:+.4f} Hz)")
    if r["xcorr"]:
        for bl, xc in r["xcorr"].items():
            print(f"  [XCORR {bl}] rho={xc['rho']:.4f}, snr={xc['snr_db']:.1f} dB, lag={xc['lag_samples']:+.3f} samp, df={xc['df_hz']:+.1f} Hz, dt={xc['dt_ns']:.2f} ns, phi={math.degrees(xc['phi_rad']):+.2f} deg")
    if r["xcorr_closure"]:
        xc = r["xcorr_closure"]
        print(f"  >> XCORR CLOSURE : delay={xc['closure_delay_ns']:+.3f} ns, phase={xc['closure_phase_deg']:+.2f} deg ({xc['closure_phase_rad']:+.4f} rad)")
