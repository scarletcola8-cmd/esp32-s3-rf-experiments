#!/usr/bin/env python3
import fcntl
import json
import os
import select
import sys
import termios
import threading
import time

PORT_A = "/dev/cu.usbmodem3112401"
PORT_B = "/dev/cu.usbmodem314401"
OUT_JSON = os.environ.get("STEPPED_FREQ_OUT", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "stepped_freq_live.json"))


class Board:
    def __init__(self, name, port):
        self.name = name
        self.port = port
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        time.sleep(0.25)
        self._drain()

    def _drain(self):
        while True:
            r, _, _ = select.select([self.fd], [], [], 0.02)
            if not r:
                break
            try:
                d = os.read(self.fd, 4096)
                if not d:
                    break
            except BlockingIOError:
                break

    def close(self):
        os.close(self.fd)

    def cmd(self, text, end_marker=None, timeout=5.0):
        self._drain()
        os.write(self.fd, (text + "\n").encode())
        t0 = time.time()
        buf = ""
        lines = []
        while time.time() - t0 < timeout:
            r, _, _ = select.select([self.fd], [], [], 0.05)
            if r:
                try:
                    chunk = os.read(self.fd, 4096)
                except BlockingIOError:
                    chunk = b""
                if chunk:
                    buf += chunk.decode(errors="replace")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line:
                            lines.append(line)
                        if end_marker is None and line.startswith(("OK ", "ERR ", "STATUS ", "PONG ")):
                            return lines
                        elif end_marker and end_marker in line:
                            return lines
            if end_marker is None and "sf>" in buf and lines:
                return lines
        if buf.strip():
            lines.append(buf.strip())
        return lines


def parse_pll_lines(lines):
    rows = []
    for ln in lines:
        if ln.startswith("PLL "):
            p = ln.split()
            if len(p) >= 13:
                rows.append({
                    "mhz": int(p[1]),
                    "rc": int(p[2]),
                    "vco_win": int(p[3]),
                    "r62_12": p[4],
                    "cap1": int(p[5]),
                    "cap2": int(p[6]),
                    "sdm": p[7],
                    "div56": int(p[8]),
                    "rx_rms": float(p[9]),
                    "dc_i": float(p[10]),
                    "dc_q": float(p[11]),
                    "clip": int(p[12]),
                })
    return rows


def parse_ping_lines(lines):
    pings = []
    ctfs = []
    for ln in lines:
        if ln.startswith("PING "):
            p = ln.split()
            if len(p) >= 12:
                pings.append({
                    "seq": int(p[1]),
                    "rel_us": int(p[2]),
                    "T1": int(p[3]),
                    "t0": int(p[4]),
                    "n_true": float(p[5]),
                    "phi0": float(p[6]),
                    "cfo_hz": float(p[7]),
                    "snr_db": float(p[8]),
                    "pk_mag": float(p[9]),
                    "n_edge": int(p[10]),
                    "ok": int(p[11]),
                })
        elif ln.startswith("CTF_A "):
            p = ln.split()
            seq = int(p[1]); freq = int(p[2]); nbins = int(p[3])
            bins = [tuple(map(float, x.split(","))) for x in p[4:4+nbins]]
            ctfs.append({"seq": seq, "freq": freq, "bins": bins})
    return pings, ctfs


def parse_pong_lines(lines):
    pongs = []
    ctfs = []
    for ln in lines:
        if ln.startswith("PONG ") and not ln.startswith("PONG tx="):
            p = ln.split()
            if len(p) >= 12:
                pongs.append({
                    "seq": int(p[1]),
                    "rel_us": int(p[2]),
                    "t0": int(p[3]),
                    "n_true": float(p[4]),
                    "T3": int(p[5]),
                    "phi0": float(p[6]),
                    "cfo_hz": float(p[7]),
                    "snr_db": float(p[8]),
                    "pk_mag": float(p[9]),
                    "n_edge": int(p[10]),
                    "frc": int(p[11]),
                })
        elif ln.startswith("CTF_B "):
            p = ln.split()
            seq = int(p[1]); freq = int(p[2]); nbins = int(p[3])
            bins = [tuple(map(float, x.split(","))) for x in p[4:4+nbins]]
            ctfs.append({"seq": seq, "freq": freq, "bins": bins})
    return pongs, ctfs


def run_step_pingpong(board_a, board_b, freq_mhz, rounds, period_ms, reply_us, tx_gain, timeout_ms=450):
    ra = board_a.cmd(f"set_freq {freq_mhz}")
    rb = board_b.cmd(f"set_freq {freq_mhz}")
    res_b = {}

    def run_b():
        res_b["lines"] = board_b.cmd(
            f"pong_run {timeout_ms} {reply_us} {tx_gain} {period_ms} {rounds}",
            end_marker="PONG_END",
            timeout=timeout_ms / 1000.0 + 1.5,
        )

    tb = threading.Thread(target=run_b)
    tb.start()
    time.sleep(0.025)
    lines_a = board_a.cmd(
        f"ping_run {rounds} {period_ms} {reply_us} {tx_gain}",
        end_marker="PING_END",
        timeout=rounds * period_ms / 1000.0 + 2.0,
    )
    tb.join()
    pings, ctf_a = parse_ping_lines(lines_a)
    pongs, ctf_b = parse_pong_lines(res_b.get("lines", []))
    return {
        "freq_mhz": freq_mhz,
        "set_a": ra[-1] if ra else "",
        "set_b": rb[-1] if rb else "",
        "pings": pings,
        "pongs": pongs,
        "ctf_a": ctf_a,
        "ctf_b": ctf_b,
    }


def main():
    ba = Board("A", PORT_A)
    bb = Board("B", PORT_B)
    data = {"timestamp": time.strftime("%Y-%m-%d %H:%M:%S %Z")}
    try:
        print("1. Initial status:", ba.cmd("status"), bb.cmd("status"), flush=True)

        # Exp 1A: Full RX-only PLL lock map (TX OFF)
        print("2. Running RX-only PLL lock map 1750..2800 MHz (step 5 MHz) on Board A & B...", flush=True)
        pll_a_lines = ba.cmd("pll_scan 1750 2800 5 45", end_marker="PLL_SCAN_END", timeout=45.0)
        pll_b_lines = bb.cmd("pll_scan 1750 2800 5 45", end_marker="PLL_SCAN_END", timeout=45.0)
        pll_a = parse_pll_lines(pll_a_lines)
        pll_b = parse_pll_lines(pll_b_lines)
        print(f"   Board A scanned {len(pll_a)} pts, in-window: {sum(1 for r in pll_a if r['vco_win']==0)}", flush=True)
        print(f"   Board B scanned {len(pll_b)} pts, in-window: {sum(1 for r in pll_b if r['vco_win']==0)}", flush=True)

        # Fine 1 MHz scans near divider and band edges on Board A
        print("   Running fine 1 MHz edge scans on Board A...", flush=True)
        edge1 = parse_pll_lines(ba.cmd("pll_scan 1790 1850 1 45", end_marker="PLL_SCAN_END", timeout=25.0))
        edge2 = parse_pll_lines(ba.cmd("pll_scan 2195 2225 1 45", end_marker="PLL_SCAN_END", timeout=20.0))
        edge3 = parse_pll_lines(ba.cmd("pll_scan 2680 2760 1 45", end_marker="PLL_SCAN_END", timeout=25.0))
        data["pll_scan_a"] = pll_a
        data["pll_scan_b"] = pll_b
        data["pll_edges_a"] = {"low": edge1, "div": edge2, "high": edge3}

        # Exp 1B: Minimal-power indoor RF lock sanity check across gaps & outer segments
        print("3. Running minimal-power (tx_gain=0, 2 bursts) RF lock sanity check...", flush=True)
        for b in (ba, bb):
            b.cmd("set_lfm_bw 4")
            b.cmd("set_rx_gain 40")
            b.cmd("set_rx_lpf 0")
            b.cmd("set_tr_mode 0 120")
            b.cmd("set_dump_ctf 0")

        check_freqs = [1860, 1905, 1975, 2065, 2155, 2275, 2355, 2380, 2440, 2550, 2655]
        sanity = []
        a_win = {r["mhz"]: r["vco_win"] for r in pll_a}
        b_win = {r["mhz"]: r["vco_win"] for r in pll_b}
        for f in check_freqs:
            if a_win.get(f, -1) == 0 and b_win.get(f, -1) == 0:
                step = run_step_pingpong(ba, bb, f, rounds=2, period_ms=20, reply_us=1500, tx_gain=0, timeout_ms=350)
                ok_a = [p for p in step["pings"] if p["ok"] == 1]
                ok_b = step["pongs"]
                print(f"   Sanity {f} MHz: A_rx={len(ok_a)}/2 B_rx={len(ok_b)}/2 "
                      f"SNR_B={ok_b[0]['snr_db'] if ok_b else -1:.1f} dB "
                      f"CFO_B={ok_b[0]['cfo_hz'] if ok_b else 0:.1f} Hz", flush=True)
                sanity.append(step)
            else:
                print(f"   Sanity {f} MHz: skipped (vco_win A={a_win.get(f)} B={b_win.get(f)})", flush=True)
        data["gap_sanity_rf"] = sanity

        # Exp 2A: 2.4 GHz ISM Pure SFCW Reciprocity Sweep (2402..2482 MHz, step 2 MHz, 4 MHz LFM, 5 sweeps)
        print("4. Running ISM SFCW Reciprocity Sweep (2402..2482 MHz, step 2 MHz, 4 MHz LFM, 5 sweeps)...", flush=True)
        for b in (ba, bb):
            b.cmd("set_lfm_bw 4")
            b.cmd("set_rx_gain 25")
            b.cmd("set_rx_lpf 0")
            b.cmd("set_tr_mode 0 120")
            b.cmd("set_dump_ctf 0")

        sfcw_freqs = list(range(2402, 2483, 2))  # 41 freqs, 80 MHz span, 84 MHz RF envelope
        sfcw_sweeps = []
        for sw in range(5):
            t_sw = time.time()
            steps = []
            ok_steps = 0
            for f in sfcw_freqs:
                st = run_step_pingpong(ba, bb, f, rounds=3, period_ms=20, reply_us=1500, tx_gain=6, timeout_ms=350)
                if any(p["ok"] == 1 for p in st["pings"]) and len(st["pongs"]) > 0:
                    ok_steps += 1
                steps.append(st)
            print(f"   SFCW sweep {sw+1}/5: {ok_steps}/{len(sfcw_freqs)} freqs OK in {time.time()-t_sw:.1f}s", flush=True)
            sfcw_sweeps.append({"sweep": sw, "steps": steps})
        data["ism_sfcw_4mhz"] = sfcw_sweeps

        # Exp 2B: 2.4 GHz ISM Wideband Sub-band Sweep with 64-bin CTF (2410..2472 MHz, step 2 MHz, 20 MHz LFM, 3 sweeps)
        print("5. Running ISM Wideband CTF Sweep (2410..2472 MHz, step 2 MHz, 20 MHz LFM, 3 sweeps)...", flush=True)
        for b in (ba, bb):
            b.cmd("set_lfm_bw 20")
            b.cmd("set_rx_gain 25")
            b.cmd("set_rx_lpf 0")
            b.cmd("set_tr_mode 0 120")
            b.cmd("set_dump_ctf 1")

        wb_freqs = list(range(2410, 2473, 2))  # 32 freqs, 62 MHz center span + 20 MHz LFM = 82 MHz strictly inside 2400..2482
        wb_sweeps = []
        for sw in range(3):
            t_sw = time.time()
            steps = []
            ok_steps = 0
            for f in wb_freqs:
                st = run_step_pingpong(ba, bb, f, rounds=2, period_ms=20, reply_us=1500, tx_gain=6, timeout_ms=350)
                if any(p["ok"] == 1 for p in st["pings"]) and len(st["pongs"]) > 0:
                    ok_steps += 1
                steps.append(st)
            print(f"   WB-CTF sweep {sw+1}/3: {ok_steps}/{len(wb_freqs)} freqs OK in {time.time()-t_sw:.1f}s", flush=True)
            wb_sweeps.append({"sweep": sw, "steps": steps})
        data["ism_wb_20mhz_ctf"] = wb_sweeps

    finally:
        # Leave both boards at 2480 MHz with TX OFF
        for b in (ba, bb):
            try:
                b.cmd("set_dump_ctf 0")
                b.cmd("set_freq 2480")
                st = b.cmd("tx_stop")
                print(f"Final {b.name} status:", st, flush=True)
                data[f"final_status_{b.name}"] = st
            except Exception as e:
                print(f"Cleanup error {b.name}:", e, flush=True)
            b.close()

    with open(OUT_JSON, "w") as fp:
        json.dump(data, fp)
    print("Saved:", OUT_JSON, f"({os.path.getsize(OUT_JSON)} bytes)", flush=True)


if __name__ == "__main__":
    main()
