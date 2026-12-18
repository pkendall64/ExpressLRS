import serial, time, sys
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
def rc_frame():
    bits = 0
    for i, v in enumerate([992] * 4 + [172] * 12): bits |= (v & 0x7FF) << (11 * i)
    return frame(0x16, bits.to_bytes(22, "little"), 0xEE)
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 460800; s.timeout = 0
s.dtr = False; s.rts = False; s.open()
rc = rc_frame(); buf = b""; nxt = time.time()
def pump(secs, want=None):
    global buf, nxt
    end = time.time() + secs; got = []
    while time.time() < end:
        if time.time() >= nxt: s.write(rc); nxt += 0.004
        buf += s.read(4096)
        while True:
            idx = [k for k in (buf.find(b"\xea"), buf.find(b"\xc8"), buf.find(b"\xee")) if k >= 0]
            if not idx: buf = buf[-1:]; break
            i = min(idx)
            if len(buf) < i + 2: break
            buf = buf[i:]; n = buf[1]
            if n < 2 or n > 62: buf = buf[1:]; continue
            if len(buf) < n + 2: break
            f = buf[:n+2]; buf = buf[n+2:]
            if crc8(f[2:-1]) != f[-1]: continue
            seen.append(f[:6].hex())
            if want and f[2] == want: got.append(f); return got
        time.sleep(0.0005)
    return got
seen = []
pump(4)
seen.clear()
s.write(frame(0x28, bytes([0xEE, 0xEA])))
r = pump(2, 0x29)
if not r: print("no device info; frames seen:", sorted(set(x[:6] for x in seen)), seen[:10]); sys.exit()
p = r[0][5:-1]; name, rest = p.split(b"\0", 1)
nparams = rest[12]
print("device:", name.decode(), "params:", nparams)
def read_param(i):
    data = b""; chunk = 0
    while True:
        s.write(frame(0x2C, bytes([0xEE, 0xEA, i, chunk])))
        r = pump(1.5, 0x2B)
        if not r: return None
        f = r[0]; pl = f[5:-1]
        if pl[0] != i: continue
        remaining = pl[1]; data += pl[2:]
        if remaining == 0: return data
        chunk += 1
for i in range(1, nparams + 1):
    d = read_param(i)
    if d is None: print(i, "no reply"); continue
    parent, typ = d[0], d[1] & 0x7F
    hidden = bool(d[1] & 0x80)
    nm, rest = d[2:].split(b"\0", 1)
    val = ""
    if typ == 9:  # TEXT_SELECTION
        opts, rest2 = rest.split(b"\0", 1)
        o = opts.decode(errors="replace").split(";")
        v = rest2[0]; val = f"{o[v] if v < len(o) else v}   [{';'.join(o)}]"
    elif typ in (0, 1): val = str(rest[0])
    elif typ == 10: val = rest.split(b"\0")[0].decode(errors="replace")
    elif typ == 12: val = rest.split(b"\0")[0].decode(errors="replace")
    print(f"{i:2d} p{parent:<2d} t{typ:<2d}{' H' if hidden else '  '} {nm.decode(errors='replace')}: {val}")
s.close()
