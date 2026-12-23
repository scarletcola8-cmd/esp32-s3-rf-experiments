#!/opt/homebrew/bin/python3.12
import argparse, json, pathlib, re, sys, threading, time
import os, select, termios

class PosixSerial:
    def __init__(self, port, baud=115200, timeout=0.2):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        # Raw mode
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.timeout = timeout
        self.buf = bytearray()

    def reset_input_buffer(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        self.buf.clear()

    def write(self, data):
        view = memoryview(data)
        while view:
            _, w, _ = select.select([], [self.fd], [], 2.0)
            if not w:
                break
            n = os.write(self.fd, view)
            view = view[n:]

    def flush(self):
        pass

    def readline(self):
        deadline = time.monotonic() + self.timeout
        while True:
            nl = self.buf.find(b"\n")
            if nl >= 0:
                line = bytes(self.buf[:nl + 1])
                del self.buf[:nl + 1]
                return line
            rem = deadline - time.monotonic()
            if rem <= 0:
                return b""
            r, _, _ = select.select([self.fd], [], [], rem)
            if not r:
                return b""
            try:
                chunk = os.read(self.fd, 4096)
                if chunk:
                    self.buf.extend(chunk)
            except BlockingIOError:
                pass

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


PORTS = {
    "A": "/dev/cu.usbmodem3112401",  # D8:85:AC:DF:6B:D8
    "B": "/dev/cu.usbmodem314401",   # D8:85:AC:DF:68:50
    "C": "/dev/cu.usbmodem212401",   # D8:85:AC:DF:73:44
}

def send_cmd(ser, cmd, expect_prefix=None, timeout=5.0):
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()
    lines = []
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        s = raw.decode("ascii", "replace").strip()
        if not s:
            continue
        lines.append(s)
        if expect_prefix and s.startswith(expect_prefix):
            break
    return lines

def parse_sf_line(line):
    m = re.match(r"^SF\s+(\d+)\s+tx_cyc=(\d+)\s+tx_rc=(-?\d+)\s+\|\s+(.+)$", line)
    if not m:
        return None
    sf = int(m.group(1))
    rec = {"sf": sf, "tx_cyc": int(m.group(2)), "tx_rc": int(m.group(3)), "rx": []}
    parts = m.group(4).split(" | ")
    for p in parts:
        rm = re.match(
            r"^r(\d+)\s+s=(\d+)\s+ok=(\d+)\s+t0=(\d+)\s+ne=(-?\d+)\s+nt=([-0-9.]+)\s+phi=([-0-9.]+)\s+cfo=([-0-9.]+)\s+snr=([-0-9.]+)\s+cl=(\d+)$",
            p.strip(),
        )
        if rm:
            rec["rx"].append({
                "r": int(rm.group(1)),
                "slot": int(rm.group(2)),
                "ok": int(rm.group(3)),
                "t0": int(rm.group(4)),
                "n_edge": int(rm.group(5)),
                "n_true": float(rm.group(6)),
                "phi0": float(rm.group(7)),
                "cfo_hz": float(rm.group(8)),
                "snr_db": float(rm.group(9)),
                "clip": int(rm.group(10)),
            })
    return rec

def read_tdma_worker(name, ser, role, n_sf, slot_ms, dump_sf, out_dict, armed_ev=None):
    ser.reset_input_buffer()
    ser.write(f"TDMA {role} {n_sf} {slot_ms} {dump_sf}\n".encode("ascii"))
    ser.flush()
    recs = []
    meta = {}
    raw_lines = []
    deadline = time.monotonic() + 25.0
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        s = raw.decode("ascii", "replace").strip()
        if not s:
            continue
        if s.startswith("SF "):
            r = parse_sf_line(s)
            if r:
                recs.append(r)
        else:
            raw_lines.append(s)
            if armed_ev and s.startswith("TDMA_ARMED"):
                armed_ev.set()
            if s.startswith("TDMA_DATA_END"):
                meta["end_line"] = s
                break
            if s.startswith("TDMA_TIMEOUT") or s.startswith("ERR "):
                meta["error"] = s
                break
    out_dict[name] = {"records": recs, "meta": meta, "logs": raw_lines}

def fetch_dump(ser, idx):
    ser.reset_input_buffer()
    ser.write(f"DUMP {idx}\n".encode("ascii"))
    ser.flush()
    header = None
    words = []
    deadline = time.monotonic() + 15.0
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        s = raw.decode("ascii", "replace").strip()
        if s.startswith("DUMP_BEGIN"):
            header = s
        elif s.startswith("D "):
            hx = s[2:]
            for i in range(0, len(hx), 5):
                words.append(int(hx[i:i+5], 16))
        elif s.startswith("DUMP_END"):
            break
        elif s.startswith("ERR "):
            return None
    if not header:
        return None
    meta = {}
    for kv in header.split()[1:]:
        k, v = kv.split("=")
        meta[k] = int(v)
    return {"meta": meta, "words": words}

def run_trial(sers, freq, tx_gain, rx_gain, tr_retune, n_sf, slot_ms, dump_sf, get_dumps=True):
    for name in ("A", "B", "C"):
        lines = send_cmd(sers[name], f"CFG {freq} {tx_gain} {rx_gain} {tr_retune}", "CFG_OK", timeout=5.0)
        ok = any(l.startswith("CFG_OK") for l in lines)
        if not ok:
            raise RuntimeError(f"CFG failed on {name}: {lines}")
    time.sleep(0.1)

    out = {}
    # Arm slaves B (role 1) and C (role 2) first and wait for TDMA_ARMED!
    ev_b, ev_c = threading.Event(), threading.Event()
    tb = threading.Thread(target=read_tdma_worker, args=("B", sers["B"], 1, n_sf, slot_ms, dump_sf, out, ev_b))
    tc = threading.Thread(target=read_tdma_worker, args=("C", sers["C"], 2, n_sf, slot_ms, dump_sf, out, ev_c))
    tb.start()
    tc.start()
    ev_b.wait(3.0)
    ev_c.wait(3.0)
    time.sleep(0.05)
    ta = threading.Thread(target=read_tdma_worker, args=("A", sers["A"], 0, n_sf, slot_ms, dump_sf, out))
    ta.start()
    ta.join()
    tb.join()
    tc.join()

    dumps = {}
    if get_dumps and dump_sf >= 0:
        for name in ("A", "B", "C"):
            dumps[name] = {}
            for idx in (0, 1):
                d = fetch_dump(sers[name], idx)
                if d:
                    dumps[name][str(idx)] = d

    return {
        "config": {
            "freq_mhz": freq,
            "tx_gain": tx_gain,
            "rx_gain": rx_gain,
            "tr_retune": tr_retune,
            "n_sf": n_sf,
            "slot_ms": slot_ms,
            "dump_sf": dump_sf,
        },
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S %Z"),
        "boards": out,
        "dumps": dumps,
    }

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--freq", type=int, default=2480)
    ap.add_argument("--tx-gain", type=int, default=4)
    ap.add_argument("--rx-gain", type=int, default=25)
    ap.add_argument("--tr-retune", type=int, default=0)
    ap.add_argument("--n-sf", type=int, default=80)
    ap.add_argument("--slot-ms", type=int, default=3)
    ap.add_argument("--dump-sf", type=int, default=25)
    ap.add_argument("--no-dumps", action="store_true")
    ap.add_argument("--reboot-after", action="store_true")
    args = ap.parse_args()

    sers = {}
    try:
        for name, port in PORTS.items():
            sers[name] = PosixSerial(port, 115200, timeout=0.2)
        time.sleep(0.2)
        for name in ("A", "B", "C"):
            lines = send_cmd(sers[name], "PING", "PONG", timeout=3.0)
            print(f"[{name}] PING -> {lines[-1] if lines else 'NO REPLY'}", flush=True)

        res = run_trial(
            sers, args.freq, args.tx_gain, args.rx_gain, args.tr_retune,
            args.n_sf, args.slot_ms, args.dump_sf, get_dumps=not args.no_dumps
        )
        out_path = pathlib.Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(res))

        # Quick summary
        for name in ("A", "B", "C"):
            recs = res["boards"][name]["records"]
            r0_ok = sum(1 for r in recs if len(r["rx"]) > 0 and r["rx"][0]["ok"])
            r1_ok = sum(1 for r in recs if len(r["rx"]) > 1 and r["rx"][1]["ok"])
            snrs0 = [r["rx"][0]["snr_db"] for r in recs if len(r["rx"]) > 0 and r["rx"][0]["ok"]]
            snrs1 = [r["rx"][1]["snr_db"] for r in recs if len(r["rx"]) > 1 and r["rx"][1]["ok"]]
            clips0 = sum(r["rx"][0]["clip"] for r in recs if len(r["rx"]) > 0 and r["rx"][0]["ok"])
            clips1 = sum(r["rx"][1]["clip"] for r in recs if len(r["rx"]) > 1 and r["rx"][1]["ok"])
            s0 = f"{sum(snrs0)/len(snrs0):.1f}dB" if snrs0 else "N/A"
            s1 = f"{sum(snrs1)/len(snrs1):.1f}dB" if snrs1 else "N/A"
            d0 = "yes" if "0" in res["dumps"].get(name, {}) else "no"
            d1 = "yes" if "1" in res["dumps"].get(name, {}) else "no"
            print(f"[{name}] recs={len(recs)} r0_ok={r0_ok} ({s0}, clip={clips0}) r1_ok={r1_ok} ({s1}, clip={clips1}) dumps={d0}/{d1}", flush=True)
    finally:
        for name, ser in sers.items():
            try:
                send_cmd(ser, "TX_OFF", "TX_OFF_OK", timeout=1.0)
                if args.reboot_after:
                    ser.write(b"REBOOT\n")
                    ser.flush()
                ser.close()
            except Exception:
                pass

if __name__ == "__main__":
    main()
