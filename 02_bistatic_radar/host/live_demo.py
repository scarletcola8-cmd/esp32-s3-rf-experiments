#!/usr/bin/env python3
"""
One-command live hand-waving / walking Doppler capture for the ESP32-S3 Bistatic Radar.
Usage:
  python3 live_demo.py --seconds 12
"""
import argparse
import json
import os
import sys
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from radar_test import DEFAULT_PORT_A, DEFAULT_PORT_B, RadarBoard

def main():
    ap = argparse.ArgumentParser(description="Live ESP32-S3 Bistatic Radar Motion Capture")
    ap.add_argument("--seconds", type=float, default=12.0, help="Capture duration in seconds")
    ap.add_argument("--interval-ms", type=int, default=25, help="Frame interval in ms (25 -> 40 Hz)")
    ap.add_argument("--tx-gain", type=int, default=6)
    ap.add_argument("--rx-gain", type=int, default=25)
    ap.add_argument("--outdir", default=os.path.join(SCRIPT_DIR, "motion_demo"))
    args = ap.parse_args()

    os.makedirs(args.outdir, exist_ok=True)
    frames = max(40, int(round(args.seconds * 1000.0 / args.interval_ms)))
    A = RadarBoard("A(6b:d8)", DEFAULT_PORT_A)
    B = RadarBoard("B(68:50)", DEFAULT_PORT_B)
    try:
        A.cmd("tx_stop"); B.cmd("tx_stop")
        A.cmd("set_freq 2480"); B.cmd("set_freq 2480")
        B.cmd("set_rx_lpf 0"); B.cmd(f"set_rx_gain {args.rx_gain}")
        print(f"Starting {args.seconds:.1f}s live radar capture ({frames} frames @ {1000/args.interval_ms:.1f} Hz)...")
        print(">>> Wave your hand or walk between the two boards NOW! <<<")
        A.cmd(f"tx_start {args.tx_gain} lfm {int(args.seconds) + 15}")
        time.sleep(0.1)
        data = B.rx_radar(frames, args.interval_ms)
        A.cmd("tx_stop")
        with open(os.path.join(args.outdir, "motion_bins.bin"), "wb") as f:
            f.write(data["bins_raw"])
        with open(os.path.join(args.outdir, "motion.json"), "w") as f:
            json.dump({"meta": data["meta"], "frames": data["frames"]}, f)
        print("DONE:", data["meta"])
        print("Saved to:", args.outdir)
        print("Final A:", A.cmd("ping").strip().splitlines()[0])
        print("Final B:", B.cmd("ping").strip().splitlines()[0])
    finally:
        A.close()
        B.close()

if __name__ == "__main__":
    main()
