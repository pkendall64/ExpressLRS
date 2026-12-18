import serial, time, sys, statistics as st
def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0xD5) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c
def rc_frame(ch):
    bits = 0
    for i, v in enumerate(ch): bits |= (v & 0x7FF) << (11 * i)
    p = bytes([0x16]) + bits.to_bytes(22, "little")
    return bytes([0xEE, len(p) + 1]) + p + bytes([crc8(p)])
s8 = lambda b: b - 256 if b > 127 else b
ATT_PORT = sys.argv[4] if len(sys.argv) > 4 else "/dev/cu.usbmodem3391339534341"
att = serial.Serial(ATT_PORT, 115200, timeout=0.3)
tx = serial.Serial(); tx.port = sys.argv[1]; tx.baudrate = 460800; tx.timeout = 0
tx.dtr = False; tx.rts = False; tx.open()
frame = rc_frame([992] * 4 + [172] * 12)
buf = b""; nxt = time.time()
def pump(secs, rec=None):
    global buf, nxt
    end = time.time() + secs
    while time.time() < end:
        if time.time() >= nxt: tx.write(frame); nxt += 0.004
        buf += tx.read(4096)
        while True:
            i = buf.find(b"\xea"); j = buf.find(b"\xc8")
            i = min([k for k in (i, j) if k >= 0], default=-1)
            if i < 0 or len(buf) < i + 2: break
            buf = buf[i:]; n = buf[1]
            if n < 2 or n > 62: buf = buf[1:]; continue
            if len(buf) < n + 2: break
            f = buf[:n+2]; buf = buf[n+2:]
            if crc8(f[2:-1]) != f[-1]: continue
            if f[2] == 0x14 and rec is not None:
                p = f[3:13]; rec.append((s8(p[0]), s8(p[1]), p[2], s8(p[3]), p[4], s8(p[7]), p[8], p[5], p[6]))
        time.sleep(0.0005)
def setatt(db):
    att.write(f"att-{db:06.2f}\r\n".encode()); att.flush()
pump(4)
steps = [float(x) for x in sys.argv[2].split(",")]
print("att   rssi1  rssi2   lq   snr  ant0%  dl_rssi dl_lq  n")
for db in steps:
    setatt(db); pump(1.0)
    r = []; pump(float(sys.argv[3]), r)
    if not r: print(f"{db:5.1f} no linkstats"); continue
    m = lambda k: st.mean(x[k] for x in r)
    print(f"{db:5.1f} {m(0):6.1f} {m(1):6.1f} {m(2):5.1f} {m(3):5.1f} {sum(x[4]==0 for x in r)/len(r):5.0%} {m(5):7.1f} {m(6):5.1f} {len(r):3d}  mode {r[-1][7]} pwr {r[-1][8]}")
setatt(0); tx.close()
