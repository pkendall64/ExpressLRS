# Holds the attenuator at a high setting and prints the link once a second, for finding RF leaks.
# Usage: leak_monitor.py <tx_port> <att_port> [attenuation_db]     Ctrl-C stops and returns to 0 dB.
# Use - as <att_port> to run without the attenuator, e.g. with a dummy load on the TX.
import serial, signal, statistics as st, sys, time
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
def stop(*_): raise KeyboardInterrupt
signal.signal(signal.SIGTERM, stop); signal.signal(signal.SIGHUP, stop)
DB = float(sys.argv[3]) if len(sys.argv) > 3 else 95.0
if not 0 <= DB <= 95.25: sys.exit("attenuation must be 0-95.25 dB")
att = None if sys.argv[2] == "-" else serial.Serial(sys.argv[2], 115200, timeout=0.3)
tx = serial.Serial(); tx.port = sys.argv[1]; tx.baudrate = 460800; tx.timeout = 0
tx.dtr = False; tx.rts = False; tx.open()
frame = rc_frame([992] * 4 + [172] * 12)
buf = b""; nxt = time.time()
def pump(secs):
    global buf, nxt
    end = time.time() + secs; rec = []
    while time.time() < end:
        if time.time() >= nxt: tx.write(frame); nxt += 0.004
        buf += tx.read(4096)
        while True:
            i = min([k for k in (buf.find(b"\xea"), buf.find(b"\xc8")) if k >= 0], default=-1)
            if i < 0 or len(buf) < i + 2: break
            buf = buf[i:]; n = buf[1]
            if n < 2 or n > 62: buf = buf[1:]; continue
            if len(buf) < n + 2: break
            f = buf[:n+2]; buf = buf[n+2:]
            if crc8(f[2:-1]) == f[-1] and f[2] == 0x14: rec.append(f[3:13])
        time.sleep(0.0005)
    return rec
def setatt(db):
    if att: att.write(f"att-{db:06.2f}\r\n".encode()); att.flush()
hist = []
try:
    if att:
        setatt(0); print("Linking at 0 dB...", flush=True); pump(5)
        setatt(DB); print(f"Attenuator at {DB:g} dB, settling...", flush=True); pump(5)
    else: print("No attenuator, waiting for a link...", flush=True); pump(8)
    print("Lower LQ = less leak. After a change, wait about 5 s. Ctrl-C stops.\n")
    print("time      LQ  avg10s   snr  rssi1  rssi2  dl_rssi")
    while True:
        r = pump(1.0); t = time.strftime("%H:%M:%S")
        if not r: print(f"{t}  no link stats from the TX", flush=True); continue
        lq = r[-1][2]; hist = (hist + [lq])[-10:]
        m = lambda k: st.mean(s8(p[k]) for p in r)
        tail = "LOST: leak is below the receiver's limit" if lq == 0 else "#" * round(lq / 2.5)
        print(f"{t} {lq:3d}  {st.mean(hist):5.1f}  {m(3):4.1f}  {m(0):6.1f} {m(1):6.1f}  {m(7):6.1f}  {tail}", flush=True)
except KeyboardInterrupt:
    pass
finally:
    tx.close()
    if att: setatt(0); time.sleep(0.2); att.close()
    print("\nStopped, attenuator back to 0 dB." if att else "\nStopped.")
