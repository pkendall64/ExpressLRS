import serial, time, sys, collections
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 420000; s.timeout = 0.1
s.dtr = False; s.rts = False; s.open()
buf = b""; t = time.time(); types = collections.Counter(); ls = []
while time.time() - t < float(sys.argv[2]):
    buf += s.read(4096)
    while len(buf) >= 4:
        i = buf.find(b"\xc8")
        if i < 0: buf = b""; break
        buf = buf[i:]
        if len(buf) < 2: break
        n = buf[1]
        if n < 2 or n > 62: buf = buf[1:]; continue
        if len(buf) < n + 2: break
        f = buf[:n+2]; buf = buf[n+2:]
        types[hex(f[2])] += 1
        if f[2] == 0x14:
            p = f[3:13]
            ls.append((round(time.time()-t,2), -p[0], -p[1], p[2], (p[3]^0x80)-0x80, p[4], p[5], p[6]))
s.close()
print("frame types:", dict(types))
print("t  rssi1 rssi2 lq snr ant rfmode pwr")
for r in ls[::max(1, len(ls)//25)]: print(r)
