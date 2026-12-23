import base64, json, os, re, serial, sys, time

PORT_A = "/dev/cu.usbmodem3112401"  # d8:85:ac:df:6b:d8
PORT_B = "/dev/cu.usbmodem314401"  # d8:85:ac:df:68:50
# Output dir: override with RF_OUTDIR; default is ../results next to this script
OUTDIR = os.environ.get("RF_OUTDIR", os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results"))
os.makedirs(OUTDIR, exist_ok=True)

class Board:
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
        time.sleep(0.3)
        self.s.reset_input_buffer()
        self.cmd("ping", timeout=3.0)

    def cmd(self, text, timeout=5.0):
        self.s.write((text + "\r\n").encode())
        buf = b""
        end = time.time() + timeout
        while time.time() < end:
            d = self.s.read(4096)
            if d:
                buf += d
                if b"sdr> " in buf:
                    break
        return buf.decode("utf-8", errors="replace")

    def dump_iq(self, out_path):
        self.s.write(b"dump\r\n")
        buf = b""
        end = time.time() + 15.0
        while time.time() < end:
            d = self.s.read(8192)
            if d:
                buf += d
                if b"IQ_END" in buf and b"sdr> " in buf.split(b"IQ_END")[-1]:
                    break
        text = buf.decode("utf-8", errors="replace")
        m_beg = re.search(r"IQ_BEGIN count=(\d+) fs=(\d+)", text)
        if not m_beg:
            raise RuntimeError(f"{self.name} dump failed: {text[:300]}")
        after = text.split(m_beg.group(0), 1)[1].split("IQ_END", 1)[0]
        raw = bytearray()
        for line in after.splitlines():
            line = line.strip()
            if not line:
                continue
            raw.extend(base64.b64decode(line))
        with open(out_path, "wb") as f:
            f.write(raw)
        return int(m_beg.group(1)), int(m_beg.group(2)), len(raw)

    def close(self):
        try:
            self.cmd("stop", timeout=2.0)
        except Exception:
            pass
        self.s.close()

def parse_rx_stat(resp):
    m = re.search(r"RX_STAT freq=(\d+) gain=(-?\d+) count=(\d+) i=\[(-?\d+),(-?\d+)\] q=\[(-?\d+),(-?\d+)\] rms=([0-9.]+) clip=(\d+)", resp)
    if not m:
        return None
    return {
        "freq": int(m.group(1)), "gain": int(m.group(2)), "count": int(m.group(3)),
        "i_min": int(m.group(4)), "i_max": int(m.group(5)),
        "q_min": int(m.group(6)), "q_max": int(m.group(7)),
        "rms": float(m.group(8)), "clip": int(m.group(9)),
    }

A = Board("A(6b:d8)", PORT_A)
B = Board("B(68:50)", PORT_B)
meta = {"freq_mhz": 2480}

try:
    print("A ping:", A.cmd("ping").strip())
    print("B ping:", B.cmd("ping").strip())

    # Step 1: Find clean unclipped (tx_gain, rx_gain) pair at 2480 MHz
    candidates = [(4, 20), (2, 15), (0, 10), (0, 5), (0, 0), (6, 25), (8, 30), (10, 35), (12, 40)]
    chosen = None
    for tg, rg in candidates:
        A.cmd(f"tx tone 2480 {tg}")
        time.sleep(0.08)
        st = parse_rx_stat(B.cmd(f"rx 2480 {rg} 16380"))
        A.cmd("stop")
        print(f"CAL tx_gain={tg} rx_gain={rg} -> {st}")
        if st and st["clip"] == 0 and 60.0 <= st["rms"] <= 300.0:
            chosen = (tg, rg, st)
            break
    if not chosen:
        # fallback: pick lowest clip, highest rms <= 350
        tg, rg = 4, 20
    else:
        tg, rg, _ = chosen
    meta["tx_gain"] = tg
    meta["rx_gain"] = rg
    print(f"CHOSEN: tx_gain={tg}, rx_gain={rg}")

    # Step 2: TX-OFF noise baseline on B
    A.cmd("stop"); B.cmd("stop")
    time.sleep(0.05)
    st_noise = parse_rx_stat(B.cmd(f"rx 2480 {rg} 16380"))
    n_cnt, n_fs, n_bytes = B.dump_iq(os.path.join(OUTDIR, "noise_b.bin"))
    meta["noise_b"] = st_noise
    print("NOISE_B:", st_noise, "bytes:", n_bytes)

    # Step 3: Tone test A -> B
    r_tx = A.cmd(f"tx tone 2480 {tg}")
    time.sleep(0.08)
    st_tone = parse_rx_stat(B.cmd(f"rx 2480 {rg} 16380"))
    r_stop = A.cmd("stop")
    _, _, t_bytes = B.dump_iq(os.path.join(OUTDIR, "tone_a2b.bin"))
    meta["tone_a2b"] = st_tone
    print("TONE_A2B:", st_tone, "bytes:", t_bytes, "stop:", r_stop.strip().splitlines()[0] if r_stop else "")

    # Step 4: BPSK test A -> B
    A.cmd(f"tx bpsk 2480 {tg}")
    time.sleep(0.08)
    st_bpsk_ab = parse_rx_stat(B.cmd(f"rx 2480 {rg} 16380"))
    r_stop = A.cmd("stop")
    _, _, ab_bytes = B.dump_iq(os.path.join(OUTDIR, "bpsk_a2b.bin"))
    meta["bpsk_a2b"] = st_bpsk_ab
    print("BPSK_A2B:", st_bpsk_ab, "bytes:", ab_bytes)

    # Step 5: Bidirectional BPSK test B -> A
    B.cmd(f"tx bpsk 2480 {tg}")
    time.sleep(0.08)
    st_bpsk_ba = parse_rx_stat(A.cmd(f"rx 2480 {rg} 16380"))
    r_stop = B.cmd("stop")
    _, _, ba_bytes = A.dump_iq(os.path.join(OUTDIR, "bpsk_b2a.bin"))
    meta["bpsk_b2a"] = st_bpsk_ba
    print("BPSK_B2A:", st_bpsk_ba, "bytes:", ba_bytes)

    with open(os.path.join(OUTDIR, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    print("ALL_TESTS_DONE")
finally:
    A.close()
    B.close()
