#!/usr/bin/env python3
"""
Host test harness v2 for ESP32-S3 OTA TWTFT & Carrier Phase Coherence live experiments.
"""
import json
import os
import sys
import threading
import time

VENDOR = os.path.expanduser("~/Desktop/ESP32-RF-Lab/FlashTool-5.7.0/vendor")
if os.path.isdir(VENDOR) and VENDOR not in sys.path:
    sys.path.insert(0, VENDOR)

import serial

PORT_A = "/dev/cu.usbmodem3112401"
PORT_B = "/dev/cu.usbmodem314401"
OUT_JSON = os.environ.get("OTA_SYNC_OUT", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "ota_sync_live_data.json"))


class Board:
    def __init__(self, name, port, baud=115200):
        self.name = name
        self.port = port
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.05)
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def send_cmd(self, cmd, end_token=None, timeout=5.0, quiet=False):
        self.ser.reset_input_buffer()
        self.ser.write((cmd.strip() + "\n").encode("utf-8"))
        self.ser.flush()
        lines = []
        t0 = time.time()
        while time.time() - t0 < timeout:
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("ota>"):
                if end_token is None and lines:
                    break
                continue
            lines.append(line)
            if end_token and line.startswith(end_token):
                break
            if end_token is None and (line.startswith("PONG ") or line.startswith("STATUS ") or line.startswith("OK ") or line.startswith("ERR ")):
                break
        if not quiet:
            print(f"[{self.name}] > {cmd}  ({len(lines)} lines)")
            if lines:
                print(f"    first: {lines[0]}")
                if len(lines) > 1:
                    print(f"    last:  {lines[-1]}")
        return lines

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


def parse_brx(lines):
    rows = []
    for ln in lines:
        if ln.startswith("BRX "):
            p = ln.split()
            if len(p) >= 8:
                rows.append({
                    "seq": int(p[1]),
                    "t0": int(p[2]),
                    "n_true": float(p[3]),
                    "phi": float(p[4]),
                    "cfo": float(p[5]),
                    "snr": float(p[6]),
                    "n_edge": int(p[7]),
                })
    return rows


def parse_ping(lines):
    rows = []
    for ln in lines:
        if ln.startswith("PING "):
            p = ln.split()
            if len(p) >= 11:
                rows.append({
                    "seq": int(p[1]),
                    "t_us": int(p[2]),
                    "T1": int(p[3]),
                    "t0": int(p[4]),
                    "n_true": float(p[5]),
                    "phi": float(p[6]),
                    "cfo": float(p[7]),
                    "snr": float(p[8]),
                    "n_edge": int(p[9]),
                    "ok": int(p[10]),
                })
    return rows


def parse_pong(lines):
    rows = []
    for ln in lines:
        if ln.startswith("PONG "):
            p = ln.split()
            if len(p) >= 11 and p[1].isdigit():
                rows.append({
                    "seq": int(p[1]),
                    "t_us": int(p[2]),
                    "t0": int(p[3]),
                    "n_true": float(p[4]),
                    "T3": int(p[5]),
                    "phi": float(p[6]),
                    "cfo": float(p[7]),
                    "snr": float(p[8]),
                    "n_edge": int(p[9]),
                    "frc": int(p[10]),
                })
    return rows


def run_beacon_test(a, b, label, rounds, period_ms, do_flip, retune, settle_us):
    print(f"\n================ {label} ================")
    a.send_cmd("set_tr_mode 0 120")
    b.send_cmd(f"set_tr_mode {retune} {settle_us}")
    rx_to = int(rounds * period_ms / 1000.0) + 2

    b_lines = []
    def run_b():
        nonlocal b_lines
        b_lines = b.send_cmd(f"beacon_rx {rx_to} {period_ms} {do_flip} 0", end_token="BRX_END", timeout=rx_to + 4)

    th = threading.Thread(target=run_b)
    th.start()
    time.sleep(0.25)
    a.send_cmd(f"beacon_tx {rounds} {period_ms} 6", end_token="BTX_END", timeout=rx_to + 4)
    th.join(timeout=rx_to + 5)
    rows = parse_brx(b_lines)
    print(f"[{label}] captured {len(rows)}/{rounds} beacons")
    return rows


def run_ping_pong(a, b, label, rounds, period_ms, reply_us, tx_gain, retune, settle_us):
    print(f"\n================ {label} ================")
    a.send_cmd(f"set_tr_mode {retune} {settle_us}")
    b.send_cmd(f"set_tr_mode {retune} {settle_us}")
    pong_timeout_s = int(rounds * period_ms / 1000.0) + 3

    b_lines = []
    def run_b():
        nonlocal b_lines
        b_lines = b.send_cmd(
            f"pong_run {pong_timeout_s} {reply_us} {tx_gain} {period_ms}",
            end_token="PONG_END",
            timeout=pong_timeout_s + 5,
        )

    th = threading.Thread(target=run_b)
    th.start()
    time.sleep(0.30)
    a_lines = a.send_cmd(
        f"ping_run {rounds} {period_ms} {reply_us} {tx_gain}",
        end_token="PING_END",
        timeout=pong_timeout_s + 5,
    )
    th.join(timeout=pong_timeout_s + 6)

    pings = parse_ping(a_lines)
    pongs = parse_pong(b_lines)
    ok_pings = sum(1 for r in pings if r["ok"] == 1)
    ok_pongs = sum(1 for r in pongs if r["frc"] == 0)
    print(f"[{label}] PING ok={ok_pings}/{len(pings)}, PONG frc=0: {ok_pongs}/{len(pongs)}")
    return {
        "meta": {
            "label": label, "rounds": rounds, "period_ms": period_ms,
            "reply_us": reply_us, "tx_gain": tx_gain, "retune": retune, "settle_us": settle_us,
        },
        "ping": pings,
        "pong": pongs,
    }


def main():
    a = Board("BoardA", PORT_A)
    b = Board("BoardB", PORT_B)
    results = {"timestamp": time.strftime("%Y-%m-%d %H:%M:%S")}

    try:
        for brd in (a, b):
            brd.send_cmd("ping")
            brd.send_cmd("set_freq 2480")
            brd.send_cmd("set_rx_lpf 0")
            brd.send_cmd("set_rx_gain 25")
            brd.send_cmd("set_tx_gain 6")

        # === Test 1: Crystal-Locked Single-Board T/R Phase Repeatability ===
        tr_base = run_beacon_test(a, b, "TR_BASELINE_RX_ONLY", rounds=150, period_ms=15, do_flip=0, retune=0, settle_us=120)
        tr_noret = run_beacon_test(a, b, "TR_FLIP_NO_RETUNE", rounds=150, period_ms=15, do_flip=1, retune=0, settle_us=120)
        tr_ret = run_beacon_test(a, b, "TR_FLIP_WITH_RETUNE", rounds=100, period_ms=25, do_flip=1, retune=1, settle_us=3000)
        results["tr_test"] = {
            "baseline_rx_only": tr_base,
            "flip_no_retune": tr_noret,
            "flip_with_retune": tr_ret,
        }

        # === Test 2: Bidirectional Ping-Pong 50 Hz (20 ms, 1.5 ms turnaround, NO PLL retune) ===
        results["pp_20ms_noret"] = run_ping_pong(
            a, b, "PP_20MS_NORETUNE", rounds=300, period_ms=20, reply_us=1500, tx_gain=6, retune=0, settle_us=120
        )

        # === Test 3: Fast Bidirectional Ping-Pong 100 Hz (10 ms, 1.5 ms turnaround, NO PLL retune) ===
        results["pp_10ms_noret"] = run_ping_pong(
            a, b, "PP_10MS_NORETUNE", rounds=350, period_ms=10, reply_us=1500, tx_gain=6, retune=0, settle_us=120
        )

        # === Test 4: Bidirectional Ping-Pong WITH PLL Retune (30 ms, 4.5 ms turnaround) ===
        results["pp_30ms_retune"] = run_ping_pong(
            a, b, "PP_30MS_RETUNE", rounds=100, period_ms=30, reply_us=4500, tx_gain=6, retune=1, settle_us=3000
        )

        os.makedirs(os.path.dirname(OUT_JSON), exist_ok=True)
        with open(OUT_JSON, "w") as f:
            json.dump(results, f)
        print(f"\nSaved live data to {OUT_JSON}")

    finally:
        print("\n=== SAFETY SHUTDOWN: Returning both boards to tx=0 idle ===")
        for brd in (a, b):
            try:
                brd.send_cmd("set_tr_mode 0 120")
                brd.send_cmd("status")
            except Exception as e:
                print(f"[{brd.name}] shutdown err: {e}")
            brd.close()


if __name__ == "__main__":
    main()
