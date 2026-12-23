import serial, sys, time
port = sys.argv[1]; out = sys.argv[2]; cmds = sys.argv[3:]
s = serial.Serial()
s.port = port; s.baudrate = 115200; s.timeout = 0.2
s.dtr = False; s.rts = False
s.open()
log = open(out, 'ab')
def rd(t):
    end = time.time() + t; buf = b''
    while time.time() < end:
        d = s.read(4096)
        if d:
            buf += d; log.write(d); log.flush()
    return buf
def until_prompt(maxt, idle=3.0):
    end = time.time() + maxt; buf = b''; last = time.time()
    while time.time() < end:
        d = s.read(4096)
        if d:
            buf += d; log.write(d); log.flush(); last = time.time()
        elif buf.rstrip().endswith(b'lte>') and time.time() - last > idle:
            return buf
    return buf
rd(2)
s.write(b'\r\n'); until_prompt(10)
for c in cmds:
    cmd, t = c.split('@')
    hdr = ('\n===== CMD: %s =====\n' % cmd).encode(); log.write(hdr); log.flush()
    s.write(cmd.encode() + b'\r\n')
    until_prompt(float(t))
s.close()
