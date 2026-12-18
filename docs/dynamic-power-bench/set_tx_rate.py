# Changes the TX packet rate over CRSF, then checks the setting and that the receiver followed.
# Usage: set_tx_rate.py <tx_port> <rate name prefix>     e.g. "500Hz" or "K1000"
# Run it with the attenuator at 0 dB: the receiver only follows the change while it is linked.
import serial, sys, time
def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0xD5) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c
def frame(t, payload, sync=0xC8):
    p = bytes([t]) + payload
    return bytes([sync, len(p) + 1]) + p + bytes([crc8(p)])
bits = 0
for i, v in enumerate([992] * 4 + [172] * 12): bits |= v << (11 * i)
rc = frame(0x16, bits.to_bytes(22, "little"), 0xEE)
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 460800; s.timeout = 0
s.dtr = False; s.rts = False; s.open()
buf = b""; nxt = time.time(); stats = None
def pump(secs, want=None):
    global buf, nxt, stats
    end = time.time() + secs
    while time.time() < end:
        if time.time() >= nxt: s.write(rc); nxt += 0.004
        buf += s.read(4096)
        while True:
            i = min([k for k in (buf.find(b"\xea"), buf.find(b"\xc8"), buf.find(b"\xee")) if k >= 0], default=-1)
            if i < 0 or len(buf) < i + 2: break
            buf = buf[i:]; n = buf[1]
            if n < 2 or n > 62: buf = buf[1:]; continue
            if len(buf) < n + 2: break
            f = buf[:n+2]; buf = buf[n+2:]
            if crc8(f[2:-1]) != f[-1]: continue
            if f[2] == 0x14: stats = f[3:13]
            if want and f[2] == want: return f[5:-1]
        time.sleep(0.0005)
def read_selection(idx):
    for _ in range(3):
        data = b""; chunk = 0
        while True:
            s.write(frame(0x2C, bytes([0xEE, 0xEA, idx, chunk])))
            r = pump(1.5, 0x2B)
            if r is None or r[0] != idx: break
            data += r[2:]; chunk += 1
            if r[1] == 0:
                name, opts, rest = data[2:].split(b"\0", 2)
                return name.decode(), opts.decode(errors="replace").split(";"), rest[0]
    sys.exit(f"no reply reading setting {idx}")
def link(): return "no link stats" if stats is None else f"uplink LQ {stats[2]}, mode {stats[5]}"
pump(5)
# Opening the port resets the TX, so wait here for the link: retrying the script would only reset it again.
end = time.time() + 40
while (stats is None or stats[2] == 0) and time.time() < end: pump(0.5)
RATE = 2
name, opts, cur = read_selection(RATE)
if name != "Packet Rate": sys.exit(f"setting {RATE} is '{name}', not Packet Rate: nothing changed")
new = [i for i, o in enumerate(opts) if o.startswith(sys.argv[2])]
if len(new) != 1: sys.exit(f"'{sys.argv[2]}' matches {len(new)} of {opts}: nothing changed")
print(f"before: {opts[cur]}, {link()}")
if stats is None or stats[2] == 0: sys.exit("receiver not linked, so it would not follow: nothing changed")
s.write(frame(0x2D, bytes([0xEE, 0xEA, RATE, new[0]])))
pump(3); stats = None; pump(6)
end = time.time() + 40
while (stats is None or stats[2] == 0) and time.time() < end: pump(0.5)
_, opts, cur = read_selection(RATE); tlm = read_selection(3)
print(f"after:  {opts[cur]}, telemetry {tlm[1][tlm[2]]}, {link()}")
s.close()
sys.exit(0 if cur == new[0] and stats is not None and stats[2] > 0 else "NOT verified: rate or link is wrong")
