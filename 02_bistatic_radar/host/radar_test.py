#!/usr/bin/env python3
"""
ESP32-S3 Two-Board Bistatic Radar Automated Host Test Suite
Zero external dependencies beyond pyserial (supports FlashTool vendor path).
Guarantees tx_stop on both boards in finally: block.
"""
import argparse
import base64
import json
import os
import re
import sys
import time

VENDOR_DIR = os.path.expanduser("~/Desktop/ESP32-RF-Lab/FlashTool-5.7.0/vendor")
if os.path.isdir(VENDOR_DIR) and VENDOR_DIR not in sys.path:
    sys.path.insert(0, VENDOR_DIR)

import serial

DEFAULT_PORT_A = "/dev/cu.usbmodem3112401"  # MAC d8:85:ac:df:6b:d8
DEFAULT_PORT_B = "/dev/cu.usbmodem314401"  # MAC d8:85:ac:df:68:50
DEFAULT_OUTDIR = os.environ.get("RADAR_OUTDIR", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "raw_captures"))


class RadarBoard:
    def __init__(self, name, port):
        self.name = name
        self.port = port
        self.s = serial.Serial()
        self.s.port = port
        self.s.baudrate = 115200
        self.s.timeout = 0.1
        self.s.dtr = False
        self.s.rts = False
        self.s.open()
        time.sleep(0.35)
        self.s.reset_input_buffer()
        # Wake prompt
        resp = self.cmd("ping", timeout=3.0)
        if "PONG" not in resp:
            time.sleep(0.5)
            resp = self.cmd("ping", timeout=3.0)
        if "PONG" not in resp:
            raise RuntimeError(f"{self.name} ({self.port}) did not reply PONG: {resp!r}")

    def cmd(self, text, timeout=5.0):
        self.s.write((text + "\r\n").encode())
        buf = b""
        end = time.time() + timeout
        while time.time() < end:
            d = self.s.read(8192)
            if d:
                buf += d
                if b"radar> " in buf:
                    break
        return buf.decode("utf-8", errors="replace")

    def rx_raw(self, count, out_bin_path):
        self.s.write(f"rx_raw {count}\r\n".encode())
        buf = b""
        end = time.time() + 25.0
        while time.time() < end:
            d = self.s.read(16384)
            if d:
                buf += d
                if b"IQ_END" in buf and b"radar> " in buf.split(b"IQ_END")[-1]:
                    break
        text = buf.decode("utf-8", errors="replace")
        stat = parse_rx_stat(text)
        m_beg = re.search(r"IQ_BEGIN count=(\d+) fs=(\d+)", text)
        if not m_beg:
            raise RuntimeError(f"{self.name} rx_raw failed: {text[:400]}")
        after = text.split(m_beg.group(0), 1)[1].split("IQ_END", 1)[0]
        raw = bytearray()
        for line in after.splitlines():
            line = line.strip()
            if not line:
                continue
            raw.extend(base64.b64decode(line))
        with open(out_bin_path, "wb") as f:
            f.write(raw)
        return stat, int(m_beg.group(1)), int(m_beg.group(2)), len(raw)

    def rx_radar(self, frames, interval_ms):
        self.s.write(f"rx_radar {frames} {interval_ms}\r\n".encode())
        buf = b""
        timeout = max(15.0, (frames * interval_ms / 1000.0) + 15.0)
        end = time.time() + timeout
        while time.time() < end:
            d = self.s.read(16384)
            if d:
                buf += d
                if b"RADAR_END" in buf and b"radar> " in buf.split(b"RADAR_END")[-1]:
                    break
        text = buf.decode("utf-8", errors="replace")
        if "RADAR_END" not in text:
            raise RuntimeError(f"{self.name} rx_radar incomplete (len={len(text)}): {text[-300:]}")
        parsed = parse_radar_stream(text)
        return parsed

    def close(self):
        try:
            self.cmd("tx_stop", timeout=2.0)
        except Exception:
            pass
        try:
            self.s.close()
        except Exception:
            pass


def parse_rx_stat(resp):
    m = re.search(
        r"RX_STAT freq=(\d+) gain=(-?\d+) lpf=(-?\d+) count=(\d+) "
        r"i=\[(-?\d+),(-?\d+)\] q=\[(-?\d+),(-?\d+)\] rms=([0-9.]+) clip=(\d+)",
        resp,
    )
    if not m:
        return None
    return {
        "freq": int(m.group(1)),
        "gain": int(m.group(2)),
        "lpf": int(m.group(3)),
        "count": int(m.group(4)),
        "i_min": int(m.group(5)),
        "i_max": int(m.group(6)),
        "q_min": int(m.group(7)),
        "q_max": int(m.group(8)),
        "rms": float(m.group(9)),
        "clip": int(m.group(10)),
    }


def parse_radar_stream(text):
    meta = {}
    m_beg = re.search(
        r"RADAR_BEGIN frames=(\d+) interval_ms=(\d+) freq=(\d+) rx_gain=(-?\d+) rx_lpf=(-?\d+) n=(\d+) r_pre=(\d+) r_post=(\d+)",
        text,
    )
    if m_beg:
        meta = {
            "frames_req": int(m_beg.group(1)),
            "interval_ms": int(m_beg.group(2)),
            "freq": int(m_beg.group(3)),
            "rx_gain": int(m_beg.group(4)),
            "rx_lpf": int(m_beg.group(5)),
            "n": int(m_beg.group(6)),
            "r_pre": int(m_beg.group(7)),
            "r_post": int(m_beg.group(8)),
        }
    m_end = re.search(r"RADAR_END ok=(\d+) elapsed_s=([0-9.]+) actual_hz=([0-9.]+)", text)
    if m_end:
        meta["ok"] = int(m_end.group(1))
        meta["elapsed_s"] = float(m_end.group(2))
        meta["actual_hz"] = float(m_end.group(3))

    frames = []
    bins_raw = bytearray()
    for line in text.splitlines():
        if not line.startswith("RF "):
            continue
        parts = line.strip().split()
        if len(parts) != 11:
            continue
        frames.append({
            "idx": int(parts[1]),
            "ts_us": int(parts[2]),
            "tau0": int(parts[3]),
            "delta_mbin": int(parts[4]),
            "n_clean": int(parts[5]),
            "peak_mag": float(parts[6]),
            "raw_phase_mrad": int(parts[7]),
            "cfo_hz": float(parts[8]),
            "clip": int(parts[9]),
        })
        bins_raw.extend(base64.b64decode(parts[10]))
    return {"meta": meta, "frames": frames, "bins_raw": bytes(bins_raw)}


def main():
    ap = argparse.ArgumentParser(description="ESP32-S3 Bistatic Radar Automated Test Suite")
    ap.add_argument("--port-a", default=DEFAULT_PORT_A)
    ap.add_argument("--port-b", default=DEFAULT_PORT_B)
    ap.add_argument("--outdir", default=DEFAULT_OUTDIR)
    ap.add_argument("--freq", type=int, default=2480)
    ap.add_argument("--frames", type=int, default=400, help="Slow-time frames for main radar capture")
    ap.add_argument("--interval-ms", type=int, default=25, help="Frame interval in ms (25 -> 40 Hz)")
    args = ap.parse_args()

    os.makedirs(args.outdir, exist_ok=True)
    A = RadarBoard("A(6b:d8)", args.port_a)
    B = RadarBoard("B(68:50)", args.port_b)
    summary = {"freq_mhz": args.freq}

    try:
        # Ensure both TX OFF and tuned
        A.cmd("tx_stop"); B.cmd("tx_stop")
        A.cmd(f"set_freq {args.freq}"); B.cmd(f"set_freq {args.freq}")
        A.cmd("set_rx_lpf 0"); B.cmd("set_rx_lpf 0")
        print("A ping:", A.cmd("ping").strip().splitlines()[0])
        print("B ping:", B.cmd("ping").strip().splitlines()[0])

        # Step 1: Gain calibration (A TX LFM -> B RX)
        candidates = [(4, 20), (2, 15), (0, 10), (0, 5), (0, 0), (6, 25), (8, 30), (10, 35)]
        chosen = None
        for tg, rg in candidates:
            B.cmd(f"set_rx_gain {rg}")
            A.cmd(f"tx_start {tg} lfm 20")
            time.sleep(0.08)
            st = parse_rx_stat(B.cmd("rx_stat 8192"))
            A.cmd("tx_stop")
            print(f"CAL tx_gain={tg} rx_gain={rg} -> {st}")
            if st and st["clip"] == 0 and 60.0 <= st["rms"] <= 280.0:
                chosen = (tg, rg, st)
                break
        if not chosen:
            tg, rg = 2, 15
        else:
            tg, rg, _ = chosen
        summary["tx_gain"] = tg
        summary["rx_gain"] = rg
        B.cmd(f"set_rx_gain {rg}")
        A.cmd(f"set_rx_gain {rg}")
        print(f"CHOSEN: tx_gain={tg}, rx_gain={rg}")

        # Step 2: TX-OFF noise baseline on B
        A.cmd("tx_stop"); B.cmd("tx_stop")
        time.sleep(0.05)
        st_noise, _, _, n_bytes = B.rx_raw(16380, os.path.join(args.outdir, "noise_b.bin"))
        summary["noise_b"] = st_noise
        print("NOISE_B:", st_noise, "bytes:", n_bytes)

        # Step 3: TX-ON raw IQ capture (LFM 20 MHz, A -> B)
        A.cmd(f"tx_start {tg} lfm 30")
        time.sleep(0.08)
        st_lfm, _, _, l_bytes = B.rx_raw(16380, os.path.join(args.outdir, "lfm_raw_a2b.bin"))
        A.cmd("tx_stop")
        summary["lfm_raw_a2b"] = st_lfm
        print("LFM_RAW_A2B:", st_lfm, "bytes:", l_bytes)

        # Step 4: TX-ON raw IQ capture (CW +1 MHz, A -> B)
        A.cmd(f"tx_start {tg} cw 30")
        time.sleep(0.08)
        st_cw, _, _, c_bytes = B.rx_raw(16380, os.path.join(args.outdir, "cw_raw_a2b.bin"))
        A.cmd("tx_stop")
        summary["cw_raw_a2b"] = st_cw
        print("CW_RAW_A2B:", st_cw, "bytes:", c_bytes)

        # Step 5: Main slow-time on-board radar capture (A -> B)
        tx_to = max(30, int(args.frames * args.interval_ms / 1000.0) + 15)
        A.cmd(f"tx_start {tg} lfm {tx_to}")
        time.sleep(0.10)
        radar_ab = B.rx_radar(args.frames, args.interval_ms)
        A.cmd("tx_stop")
        with open(os.path.join(args.outdir, "radar_a2b_bins.bin"), "wb") as f:
            f.write(radar_ab["bins_raw"])
        with open(os.path.join(args.outdir, "radar_a2b.json"), "w") as f:
            json.dump({"meta": radar_ab["meta"], "frames": radar_ab["frames"]}, f)
        summary["radar_a2b_meta"] = radar_ab["meta"]
        print("RADAR_A2B:", radar_ab["meta"], "parsed_frames:", len(radar_ab["frames"]))

        # Step 6: Role-swap sanity check (B -> A, 80 frames @ 25 ms = 2 s)
        B.cmd(f"tx_start {tg} lfm 20")
        time.sleep(0.10)
        radar_ba = A.rx_radar(80, args.interval_ms)
        B.cmd("tx_stop")
        with open(os.path.join(args.outdir, "radar_b2a_bins.bin"), "wb") as f:
            f.write(radar_ba["bins_raw"])
        with open(os.path.join(args.outdir, "radar_b2a.json"), "w") as f:
            json.dump({"meta": radar_ba["meta"], "frames": radar_ba["frames"]}, f)
        summary["radar_b2a_meta"] = radar_ba["meta"]
        print("RADAR_B2A:", radar_ba["meta"], "parsed_frames:", len(radar_ba["frames"]))

        # Step 7: Final TX=0 safety verification
        A.cmd("tx_stop"); B.cmd("tx_stop")
        pa = A.cmd("ping").strip().splitlines()[0]
        pb = B.cmd("ping").strip().splitlines()[0]
        summary["final_ping_a"] = pa
        summary["final_ping_b"] = pb
        print("FINAL_A:", pa)
        print("FINAL_B:", pb)

        with open(os.path.join(args.outdir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        print("ALL_RADAR_TESTS_DONE")
    finally:
        A.close()
        B.close()


if __name__ == "__main__":
    main()
