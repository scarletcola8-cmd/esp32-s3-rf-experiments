#!/usr/bin/env python3
import base64, json, os, re, sys, threading, time
sys.path.insert(0, os.path.expanduser("~/Desktop/ESP32-RF-Lab/FlashTool-5.7.0/vendor"))
import serial

PORTS = {
    "A": "/dev/cu.usbmodem3112401",  # d8:85:ac:df:6b:d8
    "B": "/dev/cu.usbmodem314401",  # d8:85:ac:df:68:50
    "C": "/dev/cu.usbmodem212401",  # d8:85:ac:df:73:44
}
OUTDIR = os.path.expanduser("~/Desktop/ESP32-RF-Lab/BistaticRadar/three_board_20261225")
os.makedirs(OUTDIR, exist_ok=True)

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
        resp = self.cmd("ping", timeout=3.0)
        if "PONG" not in resp:
            time.sleep(0.5)
            resp = self.cmd("ping", timeout=3.0)
        if "PONG" not in resp:
            raise RuntimeError(f"{name} ({port}) no PONG: {resp!r}")

    def cmd(self, text, timeout=5.0):
        self.s.reset_input_buffer()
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

    def rx_stat(self, count=4096):
        resp = self.cmd(f"rx_stat {count}", timeout=5.0)
        m = re.search(
            r"RX_STAT freq=(\d+) gain=(-?\d+) lpf=(-?\d+) count=(\d+) "
            r"i=\[(-?\d+),(-?\d+)\] q=\[(-?\d+),(-?\d+)\] rms=([0-9.]+) clip=(\d+)",
            resp,
        )
        if not m:
            return {"raw": resp[-200:]}
        return {
            "freq": int(m.group(1)), "gain": int(m.group(2)), "lpf": int(m.group(3)),
            "count": int(m.group(4)), "i_min": int(m.group(5)), "i_max": int(m.group(6)),
            "q_min": int(m.group(7)), "q_max": int(m.group(8)),
            "rms": float(m.group(9)), "clip": int(m.group(10)),
        }

    def rx_radar(self, frames, interval_ms):
        self.s.reset_input_buffer()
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
            raise RuntimeError(f"{self.name} rx_radar incomplete (len={len(text)}): {text[-200:]}")
        return parse_radar_stream(text)

    def close(self):
        try:
            self.cmd("tx_stop", timeout=2.0)
        except Exception:
            pass
        try:
            self.s.close()
        except Exception:
            pass

def parse_radar_stream(text):
    meta = {}
    m_beg = re.search(
        r"RADAR_BEGIN frames=(\d+) interval_ms=(\d+) freq=(\d+) rx_gain=(-?\d+) rx_lpf=(-?\d+) n=(\d+) r_pre=(\d+) r_post=(\d+)",
        text,
    )
    if m_beg:
        meta = {
            "frames_req": int(m_beg.group(1)), "interval_ms": int(m_beg.group(2)),
            "freq": int(m_beg.group(3)), "rx_gain": int(m_beg.group(4)),
            "rx_lpf": int(m_beg.group(5)), "n": int(m_beg.group(6)),
            "r_pre": int(m_beg.group(7)), "r_post": int(m_beg.group(8)),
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
            "idx": int(parts[1]), "ts_us": int(parts[2]), "tau0": int(parts[3]),
            "delta_mbin": int(parts[4]), "n_clean": int(parts[5]),
            "peak_mag": float(parts[6]), "raw_phase_mrad": int(parts[7]),
            "cfo_hz": float(parts[8]), "clip": int(parts[9]),
        })
        bins_raw.extend(base64.b64decode(parts[10]))
    return {"meta": meta, "frames": frames, "bins_raw": bytes(bins_raw)}

def run_dual_rx(rx_boards, frames, interval_ms):
    results = {}
    errors = {}
    def worker(b):
        try:
            results[b.name] = b.rx_radar(frames, interval_ms)
        except Exception as e:
            errors[b.name] = str(e)
    threads = [threading.Thread(target=worker, args=(b,)) for b in rx_boards]
    t0 = time.time()
    for t in threads: t.start()
    for t in threads: t.join()
    t1 = time.time()
    if errors:
        raise RuntimeError(f"Dual RX errors: {errors}")
    return results, t0, t1

def main():
    boards = {k: RadarBoard(k, v) for k, v in PORTS.items()}
    summary = {
        "timestamp_shanghai": time.strftime("%Y-%m-%d %H:%M:%S %Z"),
        "boards": {
            "A": "d8:85:ac:df:6b:d8",
            "B": "d8:85:ac:df:68:50",
            "C": "d8:85:ac:df:73:44",
        },
        "link_matrix": [],
        "dual_rx_runs": [],
    }
    try:
        for b in boards.values():
            b.cmd("tx_stop")
            b.cmd("set_rx_lpf 0")

        # Part 1: 6-link matrix across 5 ISM frequencies
        freqs = [2402, 2412, 2437, 2462, 2480]
        tx_gain = 6
        rx_gain = 22
        print("=== PART 1: 6-LINK MATRIX (tx_gain=6, rx_gain=22) ===", flush=True)
        for freq in freqs:
            for b in boards.values():
                b.cmd(f"set_freq {freq}")
                b.cmd(f"set_rx_gain {rx_gain}")
            # Measure noise floor on all 3 boards with TX OFF
            noise = {k: boards[k].rx_stat(4096) for k in ["A", "B", "C"]}
            for tx_name in ["A", "B", "C"]:
                rx_names = [k for k in ["A", "B", "C"] if k != tx_name]
                boards[tx_name].cmd(f"tx_start {tx_gain} lfm 15")
                time.sleep(0.15)
                try:
                    sig_stats = {rn: boards[rn].rx_stat(4096) for rn in rx_names}
                    res, _, _ = run_dual_rx([boards[rn] for rn in rx_names], 80, 25)
                finally:
                    boards[tx_name].cmd("tx_stop")
                for rn in rx_names:
                    fr = res[rn]["frames"]
                    mags = sorted([f["peak_mag"] for f in fr])
                    clips = sum(f["clip"] for f in fr)
                    med_mag = mags[len(mags)//2] if mags else 0.0
                    mean_mag = sum(mags)/len(mags) if mags else 0.0
                    entry = {
                        "freq": freq, "tx": tx_name, "rx": rn,
                        "tx_gain": tx_gain, "rx_gain": rx_gain,
                        "noise_rms": noise[rn].get("rms"),
                        "noise_clip": noise[rn].get("clip"),
                        "sig_rms": sig_stats[rn].get("rms"),
                        "sig_clip": sig_stats[rn].get("clip"),
                        "frames": len(fr),
                        "peak_mag_median": round(med_mag, 4),
                        "peak_mag_mean": round(mean_mag, 4),
                        "radar_clips_total": clips,
                    }
                    summary["link_matrix"].append(entry)
                    print(f"  {freq} MHz {tx_name}->{rn}: noise_rms={entry['noise_rms']:.2f} sig_rms={entry['sig_rms']:.2f} med_peak={med_mag:.2f} clips={clips}", flush=True)

        # Part 2: Simultaneous Dual-RX 20s captures (A TX -> B & C RX simultaneously)
        print("=== PART 2: SIMULTANEOUS DUAL-RX (A -> B & C, 800 frames @ 40 Hz) ===", flush=True)
        configs = [
            {"tag": "dual_2402_tx8_rx20", "freq": 2402, "tx_gain": 8, "rx_gain": 20},
            {"tag": "dual_2480_tx10_rx25", "freq": 2480, "tx_gain": 10, "rx_gain": 25},
        ]
        for cfg in configs:
            freq, tg, rg, tag = cfg["freq"], cfg["tx_gain"], cfg["rx_gain"], cfg["tag"]
            for b in boards.values():
                b.cmd("tx_stop")
                b.cmd(f"set_freq {freq}")
                b.cmd(f"set_rx_gain {rg}")
            noise_b = boards["B"].rx_stat(4096)
            noise_c = boards["C"].rx_stat(4096)
            boards["A"].cmd(f"tx_start {tg} lfm 45")
            time.sleep(0.2)
            try:
                sig_b = boards["B"].rx_stat(4096)
                sig_c = boards["C"].rx_stat(4096)
                res, t0, t1 = run_dual_rx([boards["B"], boards["C"]], 800, 25)
            finally:
                boards["A"].cmd("tx_stop")

            run_info = {
                "tag": tag, "freq": freq, "tx": "A", "tx_gain": tg, "rx_gain": rg,
                "host_t0": t0, "host_t1": t1,
                "noise": {"B": noise_b, "C": noise_c},
                "sig": {"B": sig_b, "C": sig_c},
                "rx": {},
            }
            for rn in ["B", "C"]:
                d = res[rn]
                bin_path = os.path.join(OUTDIR, f"{tag}_{rn}_bins.bin")
                json_path = os.path.join(OUTDIR, f"{tag}_{rn}_meta.json")
                with open(bin_path, "wb") as f:
                    f.write(d["bins_raw"])
                with open(json_path, "w") as f:
                    json.dump({"meta": d["meta"], "frames": d["frames"]}, f)
                mags = sorted([f["peak_mag"] for f in d["frames"]])
                clips = sum(f["clip"] for f in d["frames"])
                run_info["rx"][rn] = {
                    "ok": d["meta"].get("ok"),
                    "actual_hz": d["meta"].get("actual_hz"),
                    "med_peak": round(mags[len(mags)//2], 4) if mags else 0,
                    "clips": clips,
                    "bins_bytes": len(d["bins_raw"]),
                }
                print(f"  {tag} A->{rn}: ok={d['meta'].get('ok')} hz={d['meta'].get('actual_hz')} med_peak={run_info['rx'][rn]['med_peak']} clips={clips} bytes={len(d['bins_raw'])}", flush=True)
            summary["dual_rx_runs"].append(run_info)

        with open(os.path.join(OUTDIR, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        print("DONE! Saved to", OUTDIR, flush=True)
    finally:
        for b in boards.values():
            try:
                b.cmd("tx_stop")
                b.cmd("set_freq 2480")
            except Exception:
                pass
            b.close()

if __name__ == "__main__":
    main()

