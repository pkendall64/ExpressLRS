# Sweeps the attenuator in 1 dB steps for a list of packet rates and logs every link stats report to CSV.
# Usage: sweep_csv.py <tx_port> <att_port> <out_dir> <band> <rate,rate,...|all> [max_db=95]
#   e.g. sweep_csv.py /dev/cu.usbserial-14310 /dev/cu.usbmodem3391339534341 data/lr1121 2.4GHz 500Hz,K1000
#        sweep_csv.py --check [<tx_port> <att_port>]
#   Quick leak check on 2.4 GHz 50Hz, 1 to 2 minutes, nothing saved. Finds the ports itself if they are not given.
# Writes <out_dir>/<band>/<rate>.csv, one row per report. A finished file is skipped, so a stopped run can be resumed.
# The port stays open throughout, because opening it resets the TX. Settings are changed at 0 dB, while linked.
import csv, glob, os, re, serial, sys, time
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
s8 = lambda b: b - 256 if b > 127 else b
def find_port(pattern):
    found = glob.glob(pattern)
    if len(found) != 1: sys.exit(f"expected one port matching {pattern}, found {found}: give both ports")
    return found[0]
CHECK = sys.argv[1:2] == ["--check"]
if CHECK:
    tx_port, att_port = sys.argv[2:4] or (find_port("/dev/cu.usbserial*"), find_port("/dev/cu.usbmodem*"))
    out_dir, band, rates = None, "2.4GHz", "50Hz"
else: tx_port, att_port, out_dir, band, rates = sys.argv[1:6]
MAX_DB = int(sys.argv[6]) if len(sys.argv) > 6 and not CHECK else 95
FIELDS = "att_db,settled,t_s,rssi1,rssi2,lq,snr,antenna,rf_mode,tx_power,dl_rssi,dl_lq,dl_snr".split(",")
bits = 0
for i, v in enumerate([992] * 4 + [172] * 12): bits |= v << (11 * i)
RC = frame(0x16, bits.to_bytes(22, "little"), 0xEE)
buf = b""; nxt = time.time(); stats = None
def log(msg): print(time.strftime("%H:%M:%S"), msg, flush=True)
def pump(secs, want=None, on_stats=None):
    """Keep RC frames flowing and handle replies. Returns the payload of the first frame of type `want`."""
    global buf, nxt, stats
    end = time.time() + secs
    while time.time() < end:
        now = time.time()
        if now >= nxt: tx.write(RC); nxt = max(nxt + 0.004, now - 0.02)
        buf += tx.read(4096)
        while True:
            i = min([k for k in (buf.find(b"\xea"), buf.find(b"\xc8"), buf.find(b"\xee")) if k >= 0], default=-1)
            if i < 0 or len(buf) < i + 2: break
            buf = buf[i:]; n = buf[1]
            if n < 2 or n > 62: buf = buf[1:]; continue
            if len(buf) < n + 2: break
            f = buf[:n+2]
            if crc8(f[2:-1]) != f[-1]: buf = buf[1:]; continue
            buf = buf[n+2:]
            if f[2] == 0x14 and len(f) >= 14:
                p = f[3:13]
                stats = [s8(p[0]), s8(p[1]), p[2], s8(p[3]), p[4], p[5], p[6], s8(p[7]), p[8], s8(p[9])]
                if on_stats: on_stats(stats)
            if want and f[2] == want: return f[5:-1]
        time.sleep(0.0005)
def set_att(db):
    for _ in range(3):
        att.reset_input_buffer(); att.write(f"att-{db:06.2f}\r\n".encode()); att.flush()
        end = time.time() + 1.0; reply = b""
        while b"OK" not in reply and time.time() < end:
            pump(0.05); reply += att.read(att.in_waiting)
        if b"OK" in reply: return
    raise RuntimeError(f"attenuator did not accept {db} dB")
def wait_link(secs):
    end = time.time() + secs
    while time.time() < end:
        pump(0.5)
        if stats and stats[2] >= 90 and stats[8] >= 50: return True
    return False
def read_selection(idx, want_name):
    for _ in range(5):
        data = b""; chunk = 0
        while True:
            tx.write(frame(0x2C, bytes([0xEE, 0xEA, idx, chunk])))
            r = pump(1.5, 0x2B)
            if r is None or r[0] != idx: break
            data += r[2:]; chunk += 1
            if r[1] == 0:
                name, opts, rest = data[2:].split(b"\0", 2)
                if name.decode() != want_name: raise RuntimeError(f"setting {idx} is {name}, not {want_name}")
                return opts.decode(errors="replace").split(";"), rest[0]
    raise RuntimeError(f"no reply reading setting {idx} ({want_name})")
label = lambda opt: opt.split("(")[0].strip()
def select(idx, name, wanted):
    """Set a menu option by its label, then confirm it and the link."""
    global stats
    for _ in range(3):
        opts, cur = read_selection(idx, name)
        new = [i for i, o in enumerate(opts) if label(o) == wanted]
        if len(new) != 1: raise RuntimeError(f"'{wanted}' not found once in {opts}")
        if cur != new[0]:
            tx.write(frame(0x2D, bytes([0xEE, 0xEA, idx, new[0]])))
            pump(4)      # old link stats are repeated for up to 3 s
        stats = None
        if wait_link(60) and read_selection(idx, name)[1] == new[0]: return opts[new[0]]
    raise RuntimeError(f"no link after selecting {wanted}")
# Changing "RF Band" picks that band's fastest rate. For 900 MHz that is K1000 Full, which every LR receiver has. For
# 2.4 GHz it is F1000, which an LR1121 receiver rejects, and with lock-on-first-connection it then stays on its old rate
# and never finds the TX. So go to 2.4 GHz by writing a rate instead: Packet Rate takes an absolute index, and the TX
# accepts 2.4 GHz ones while showing 900 MHz (not the other way round). The index is for an LR2021 TX: 7 is 500Hz.
def select_band(wanted):
    global stats
    opts, cur = read_selection(1, "RF Band")
    if opts[cur] == wanted: return wanted
    if wanted not in opts: raise RuntimeError(f"no band {wanted} in {opts}")
    if not wait_link(20): log("no link before the band change: the receiver may not follow")
    if wanted == "2.4GHz": write = [0xEE, 0xEA, 2, 7]
    else: write = [0xEE, 0xEA, 1, opts.index(wanted)]
    tx.write(frame(0x2D, bytes(write)))
    pump(4); stats = None
    if not wait_link(20): log("no link yet after the band change")
    opts, cur = read_selection(1, "RF Band")
    if opts[cur] != wanted: raise RuntimeError(f"band is {opts[cur]}, not {wanted}")
    return wanted
def sweep(rate, first):
    path = os.path.join(out_dir, band, rate.replace(" ", "_") + ".csv")
    if os.path.exists(path): log(f"{rate}: already done, skipped"); return
    set_att(0)
    if not first: wait_link(30)    # the receiver follows a change fastest while linked, otherwise it has to search
    shown = select(2, "Packet Rate", rate)
    hz = int(re.search(r"\d+", rate)[0])
    # LQ covers the last 100 packets, so let that window refill after each step.
    settle = max(1.2, 100 / hz + 0.5); record = max(3.0, 200 / hz + 0.5)
    pump(3); log(f"{shown}: start, mode {stats[5]}, RSSI {stats[0]}, LQ {stats[2]}, {settle + record:.1f} s per step")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    mode = stats[5]; dead = 0; start = time.time()
    with open(path + ".partial", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(FIELDS)
        for db in range(0, MAX_DB + 1):
            set_att(db); t0 = time.time(); lqs = []
            def rec(st):
                t = time.time() - t0
                w.writerow([db, int(t >= settle), f"{t:.2f}"] + st)
                if t >= settle: lqs.append(st[2])
            pump(settle + record, on_stats=rec); fh.flush()
            if db % 10 == 0: log(f"  {db} dB: RSSI {stats[0]}, LQ {sum(lqs) / max(len(lqs), 1):.0f}, SNR {stats[3]}")
            if stats[5] != mode: raise RuntimeError(f"rate changed from mode {mode} to {stats[5]}")
            # Once the link is lost the receiver searches other rates, so weaker steps would say nothing.
            dead = dead + 1 if lqs and max(lqs) == 0 else 0
            if dead >= 2: break
    os.rename(path + ".partial", path)
    log(f"{rate}: done, last step {db} dB{' (link lost)' if dead else ''}, {(time.time() - start) / 60:.1f} min")
def leak_check():
    """50Hz is the most sensitive 2.4 GHz rate. At 95 dB the wired signal is about 20 dB too weak for it, so any link
    there is leakage. Without a leak it should reach 10% loss near 74 dB (-115 dBm, with -1 dBm out and the 40 dB pad)."""
    def measure(db, settle=3):
        lqs = []; snrs = []
        def rec(st): lqs.append(st[2]); snrs.append(st[3])
        set_att(db); pump(settle)      # LQ covers the last 2 s
        pump(4, on_stats=rec)
        if not lqs: raise RuntimeError("no link stats from the TX")
        lq = sum(lqs) / len(lqs); snr = sum(snrs) / len(snrs)
        log(f"  {db} dB: LQ {lq:.0f}, SNR {snr:.1f}" if max(lqs) else f"  {db} dB: link lost")
        return lq, max(lqs)
    if measure(0)[0] < 95: return "NOT VALID: poor link at 0 dB, check the wiring"
    # Settle for longer here: when the link drops, old link stats are repeated for up to 3 s.
    if measure(95, 6)[1] > 0: return "LEAK: still linked at 95 dB"
    set_att(0)
    if not wait_link(60): return "NOT VALID: no link again at 0 dB"
    prev = None
    for db in range(68, 81, 2):
        lq = measure(db)[0]
        if lq < 90:
            if prev is None: return f"LEAK or wrong power: already losing packets at {db} dB, expected about 74 dB"
            loss = prev[0] + 2 * (prev[1] - 90) / (prev[1] - lq)
            good = 72 <= loss <= 78
            return f"{'PASS' if good else 'SUSPECT'}: lost at 95 dB, 10% loss at {loss:.1f} dB (expected about 74)"
        prev = db, lq
    return "SUSPECT: lost at 95 dB, but under 10% loss at 80 dB (expected about 74)"
att = serial.Serial(att_port, 115200, timeout=0)
tx = serial.Serial(); tx.port = tx_port; tx.baudrate = 460800; tx.timeout = 0
tx.dtr = False; tx.rts = False; tx.open()
failed = []
try:
    pump(4); set_att(0)
    if CHECK and not wait_link(60): sys.exit("NOT VALID: no link at 0 dB")
    log(f"band: {select_band(band)}")
    opts, _ = read_selection(2, "Packet Rate")
    todo = [label(o) for o in opts if o] if rates == "all" else rates.split(",")
    log(f"available: {[label(o) for o in opts if o]}")
    if CHECK:
        log(f"rate: {select(2, 'Packet Rate', rates)}")
        result = leak_check(); log(result)
        if not result.startswith("PASS"): failed.append("leak check")
        todo = []
    for i, r in enumerate(todo):
        try: sweep(r, i == 0)
        except RuntimeError as e: failed.append(r); log(f"{r}: FAILED, {e}")
finally:
    att.write(b"att-000.00\r\n"); att.flush(); time.sleep(0.2)
    tx.close(); att.close()
if failed: sys.exit(f"failed: {failed}")
