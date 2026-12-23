#!/usr/bin/env python3
import json
import os
import select
import sys
import termios
import threading
import time

PORT_A = "/dev/cu.usbmodem3112401"
PORT_B = "/dev/cu.usbmodem314401"
OUT_JSON = os.environ.get("STEPPED_FREQ_OUT", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "stepped_freq_live_v2.json"))


class Board:
    def __init__(self, name, port):
        self.name = name
        self.port = port
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0; attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200; attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0; attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        time.sleep(0.25)
        self._drain()

    def _drain(self):
        while True:
            r, _, _ = select.select([self.fd], [], [], 0.02)
            if not r:
                break
            try:
                if not os.read(self.fd, 4096):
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
            r, _, _ = select.select([self.fd], [], [], 0.03)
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
                    "mhz": int(p[1]), "rc": int(p[2]), "vco_win": int(p[3]),
                    "r62_12": p[4], "cap1": int(p[5]), "cap2": int(p[6]),
                    "sdm": p[7], "div56": int(p[8]),
                    "rx_rms": float(p[9]), "dc_i": float(p[10]), "dc_q": float(p[11]),
                    "clip": int(p[12]),
                })
    return rows


def parse_ping_lines(lines):
    pings, ctfs = [], []
    for ln in lines:
        if ln.startswith("PING "):
            p = ln.split()
            if len(p) >= 12:
                pings.append({
                    "seq": int(p[1]), "rel_us": int(p[2]), "T1": int(p[3]), "t0": int(p[4]),
                    "n_true": float(p[5]), "phi0": float(p[6]), "cfo_hz": float(p[7]),
                    "snr_db": float(p[8]), "pk_mag": float(p[9]), "n_edge": int(p[10]), "ok": int(p[11]),
                })
        elif ln.startswith("CTF_A "):
            p = ln.split()
            nbins = int(p[3])
            ctfs.append({"seq": int(p[1]), "freq": int(p[2]),
                         "bins": [tuple(map(float, x.split(","))) for x in p[4:4+nbins]]})
    return pings, ctfs


def parse_pong_lines(lines):
    pongs, ctfs = [], []
    for ln in lines:
        if ln.startswith("PONG ") and not ln.startswith("PONG tx="):
            p = ln.split()
            if len(p) >= 12:
                pongs.append({
                    "seq": int(p[1]), "rel_us": int(p[2]), "t0": int(p[3]), "n_true": float(p[4]),
                    "T3": int(p[5]), "phi0": float(p[6]), "cfo_hz": float(p[7]),
                    "snr_db": float(p[8]), "pk_mag": float(p[9]), "n_edge": int(p[10]), "frc": int(p[11]),
                })
        elif ln.startswith("CTF_B "):
            p = ln.split()
            nbins = int(p[3])
            ctfs.append({"seq": int(p[1]), "freq": int(p[2]),
                         "bins": [tuple(map(float, x.split(","))) for x in p[4:4+nbins]]})
    return pongs, ctfs


def run_step_pingpong(board_a, board_b, freq_mhz, rounds, period_ms, reply_us, tx_gain, timeout_ms=400):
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
    time.sleep(0.020)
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
        # 1. Fine 1 MHz edge scans on Board A (high edge) & Board B (low, div notch, high)
        print("1. Fine 1 MHz PLL edge scans on Board A & B...", flush=True)
        data["pll_edges"] = {
            "a_high": parse_pll_lines(ba.cmd("pll_scan 2775 2805 1 45", end_marker="PLL_SCAN_END", timeout=15.0)),
            "b_low":  parse_pll_lines(bb.cmd("pll_scan 1835 1860 1 45", end_marker="PLL_SCAN_END", timeout=15.0)),
            "b_div":  parse_pll_lines(bb.cmd("pll_scan 2200 2230 1 45", end_marker="PLL_SCAN_END", timeout=15.0)),
            "b_high": parse_pll_lines(bb.cmd("pll_scan 2775 2805 1 45", end_marker="PLL_SCAN_END", timeout=15.0)),
        }

        # 2. Minimal-power indoor RF lock sanity check across ALL 5 gaps + outer segments
        print("2. Minimal-power RF lock sanity check (tx_gain=0, rx_gain=50, reply_us=2500)...", flush=True)
        for b in (ba, bb):
            b.cmd("set_lfm_bw 4")
            b.cmd("set_rx_gain 50")
            b.cmd("set_rx_lpf 0")
            b.cmd("set_tr_mode 0 120")
            b.cmd("set_dump_ctf 0")

        check_freqs = [1860, 1905, 1975, 2065, 2155, 2275, 2355, 2380, 2440, 2550, 2655, 2750]
        sanity = []
        for f in check_freqs:
            st = run_step_pingpong(ba, bb, f, rounds=6, period_ms=15, reply_us=2500, tx_gain=0, timeout_ms=260)
            ok_a = [p for p in st["pings"] if p["ok"] == 1]
            ok_b = st["pongs"]
            snr_b = ok_b[-1]["snr_db"] if ok_b else -1.0
            cfo_b = ok_b[-1]["cfo_hz"] if ok_b else 0.0
            snr_a = ok_a[-1]["snr_db"] if ok_a else -1.0
            cfo_a = ok_a[-1]["cfo_hz"] if ok_a else 0.0
            print(f"   Sanity {f} MHz: A_rx={len(ok_a)}/6 (SNR={snr_a:.1f},CFO={cfo_a:.1f}) | "
                  f"B_rx={len(ok_b)}/6 (SNR={snr_b:.1f},CFO={cfo_b:.1f})", flush=True)
            sanity.append(st)
        data["gap_sanity_rf"] = sanity

        # 3. ISM Pure SFCW Reciprocity Sweep (2402..2482 MHz, step 2 MHz, 4 MHz LFM, 5 sweeps, reply_us=2500)
        print("3. ISM SFCW Reciprocity Sweep (2402..2482 MHz, step 2 MHz, 4 MHz LFM, 5 sweeps)...", flush=True)
        for b in (ba, bb):
            b.cmd("set_lfm_bw 4")
            b.cmd("set_rx_gain 25")
            b.cmd("set_rx_lpf 0")
            b.cmd("set_tr_mode 0 120")
            b.cmd("set_dump_ctf 0")

        sfcw_freqs = list(range(2402, 2483, 2))
        sfcw_sweeps = []
        for sw in range(5):
            t_sw = time.time()
            steps = []
            ok_steps = 0
            for f in sfcw_freqs:
                st = run_step_pingpong(ba, bb, f, rounds=6, period_ms=15, reply_us=2500, tx_gain=6, timeout_ms=260)
                if any(p["ok"] == 1 for p in st["pings"]) and len(st["pongs"]) > 0:
                    ok_steps += 1
                steps.append(st)
            print(f"   SFCW sweep {sw+1}/5: {ok_steps}/{len(sfcw_freqs)} freqs OK in {time.time()-t_sw:.1f}s", flush=True)
            sfcw_sweeps.append({"sweep": sw, "steps": steps})
        data["ism_sfcw_4mhz"] = sfcw_sweeps

        # 4. ISM Wideband Sub-band CTF Sweep (2410..2472 MHz, step 2 MHz, 20 MHz LFM, 3 sweeps, reply_us=2500)
        print("4. ISM Wideband CTF Sweep (2410..2472 MHz, step 2 MHz, 20 MHz LFM, 3 sweeps)...", flush=True)
        for b in (ba, bb):
            b.cmd("set_lfm_bw 20")
            b.cmd("set_rx_gain 25")
            b.cmd("set_rx_lpf 0")
            b.cmd("set_tr_mode 0 120")
            b.cmd("set_dump_ctf 1")

        wb_freqs = list(range(2410, 2473, 2))
        wb_sweeps = []
        for sw in range(3):
            t_sw = time.time()
            steps = []
            ok_steps = 0
            for f in wb_freqs:
                st = run_step_pingpong(ba, bb, f, rounds=5, period_ms=15, reply_us=2500, tx_gain=6, timeout_ms=240)
                if any(p["ok"] == 1 for p in st["pings"]) and len(st["pongs"]) > 0:
                    ok_steps += 1
                steps.append(st)
            print(f"   WB-CTF sweep {sw+1}/3: {ok_steps}/{len(wb_freqs)} freqs OK in {time.time()-t_sw:.1f}s", flush=True)
            wb_sweeps.append({"sweep": sw, "steps": steps})
        data["ism_wb_20mhz_ctf"] = wb_sweeps

    finally:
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
