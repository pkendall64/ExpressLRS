# Compares dynamic power algorithms in a closed loop on the measured receivers: today's, today's with tuned constants,
# the proposal, and variants. Usage: compare.py main | tune | checks | seeds
# Unlike replay.py, LQ is a true 100-packet window, so it lags as it does in flight, and results are packets really lost.
# Assumed, not measured: nominal power steps, the fading model, interference as a loss of SNR with RSSI unchanged, and
# telemetry that always arrives. Only clean data is used: the SX1280 run leaked, so it can't be replayed.
import collections, math, multiprocessing, os, random, statistics as st, sys
from analyse import TABLE, load, cross
STEPS = [0, 4, 7, 10, 14, 17, 20]      # 10 mW to 1 W, in dB above 10 mW
SF = {"2.4GHz": {"500Hz": 5, "333Hz_Full": 5, "250Hz": 6, "150Hz": 7, "100Hz_Full": 7, "50Hz": 8},
      "915MHz": {"250Hz": 5, "200Hz_Full": 5, "200Hz": 6, "100Hz_Full": 6, "D50Hz": 6, "100Hz": 7, "50Hz": 8, "25Hz": 9}}
HZ = lambda rate: {"DK500": 1000, "DK250": 1000, "D50Hz": 200}.get(rate) or int("".join(c for c in rate if c.isdigit()))
class Link:
    def __init__(s, chip, band, rate, bias=0, wrap=False):
        d = load(os.path.join("data", chip, band, rate + ".csv")); s.top = max(d); s.t = TABLE[band][rate]; s.sf = SF[band].get(rate); s.hz = HZ(rate)
        s.p = [min(1, st.mean(d[k]["lq"]) / 100) for k in range(s.top + 1)]; s.d = [d[k] for k in range(s.top + 1)]
        s.p = [1.0 if v > .985 else v for v in s.p]; s.bias = bias; s.wrap = wrap
        s.k10 = cross(list(range(s.top + 1)), [v * 100 for v in s.p], 90)
    def at(s, a):
        a = min(max(a, 0), s.top); k = int(a); return min(k + (random.random() < a - k), s.top)
    def pok(s, a):
        a = min(max(a, 0), s.top); k = min(int(a), s.top - 1); return s.p[k] + (s.p[k + 1] - s.p[k]) * (a - k)
    def rssi(s, a):
        v = random.choice(s.d[s.at(a)]["rssi1"])
        return v if s.wrap else (-127 if v >= -30 and a > 60 else v) + s.bias    # undo the SX127x int8 wrap
    def snr4(s, a):                    # quarter dB, as the firmware sees it. The log is whole dB, rounded toward zero.
        v = random.choice(s.d[s.at(a)]["snr"]); q = random.randrange(4)
        return v * 4 + (q if v > 0 else -q if v < 0 else random.randrange(-3, 4))
TOP = len(STEPS) - 1
class Current:
    """DynamicPower_Update(). kup, kdn: sigma multipliers; gate: RSSI margin that allows SNR increases (None = no gate);
    hold: seconds between decreases; diff: LQ drop that jumps to max; floor: margin needed to go down (not in the firmware)."""
    def __init__(s, l, kup=3.25, kdn=.5, gate=21, hold=0, diff=20, lqup=85, floor=None, table=False):
        s.l = l; s.kup, s.kdn, s.gate, s.hold, s.diff, s.lqup, s.floor, s.table = kup, kdn, gate, hold, diff, lqup, floor, table
        s.avg = 100 << 16; s.win = collections.deque(maxlen=48); s.rs = []; s.last = -9
    def step(s, now, p, rep):
        if rep is None: return p
        rssi, lq, snr = rep; t = s.l.t; start = p; avg = s.avg >> 16; s.avg = (7 * s.avg + (lq << 16)) // 8
        if rssi >= -5: p = max(p - 1, 0); start = p
        if avg - lq >= s.diff or lq <= 50: return TOP
        ok_dn = now - s.last >= s.hold - .01 and (s.floor is None or rssi - t[0] >= s.floor)
        if len(t) == 1:
            s.rs.append(rssi)
            if len(s.rs) >= 5:
                m = st.fmean(s.rs); s.rs = []
                if m < t[0] + 15: p = min(p + 1, TOP)
                elif m > t[0] + 21 and avg >= 95: p = max(p - 1, 0)
        else:
            up, dn = t[1] * 4, t[2] * 4
            if lq >= 99: s.win.append(snr)
            if len(s.win) == 48 and not s.table:
                n = 48; sm = sum(s.win); m = sm / n; sd = math.sqrt(max(sum(v * v for v in s.win) / n - m * m, 0))
                k = s.kup if lq >= 100 else max(s.kup - (100 - lq) * (s.kup - .25) / 15, .25)
                dn = int(m + sd * s.kdn); up = min(int(m - sd * k), dn - 4)
            head = TOP - p
            if snr >= dn and avg >= 95 and ok_dn:
                if p: s.last = now
                p = max(p - 1, 0)
            bad = s.gate is None or rssi <= t[0] + s.gate or avg <= 95
            while snr <= up and head > 0 and bad: p = min(p + 1, TOP); snr += 8; head -= 1
        return p + 1 if start < TOP and p == start and lq <= s.lqup else p
THR = {5: (2, 6), 6: (0, 3), 7: (0, 4), 8: (0, 4), 9: (0, 4)}
class Proposed:
    """Section 4.3, on 250 ms ticks. margin: RSSI margin on LoRa (None = SNR and LQ only); literal: a tick with no
    LinkStats restarts the down timer, as rule 8 is written. FSK always uses fsk."""
    def __init__(s, l, margin=15, thr=THR, literal=False, usesnr=True, fsk=15, hold=1.0):
        s.l = l; s.m = margin if l.sf else fsk; s.thr = thr[l.sf] if l.sf and usesnr else None; s.lit = literal; s.hold = hold
        s.acc = []; s.next = .25; s.since = None
    def step(s, now, p, rep):
        if rep: s.acc.append(rep)
        if now + 1e-6 < s.next: return p
        s.next += .25
        if not s.acc:
            if s.lit: s.since = None
            return p
        rssi, lq, snr = (min(c) for c in zip(*s.acc)); s.acc = []; snr /= 4; mg = rssi - s.l.t[0]
        if rssi >= -5 and not (s.l.sf and snr < 0): s.since = None; return max(p - 1, 0)
        if lq < 50: s.since = None; return TOP
        n = 2 if lq < 80 else 1 if lq < 95 else 0
        if s.m is not None: n = max(n, math.ceil((s.m - mg) / 3))
        if s.thr: n = max(n, math.ceil((s.thr[0] - snr) / 3))
        if n > 0: s.since = None; return min(p + n, TOP)
        if (s.m is None or mg >= s.m + 6) and (not s.thr or snr >= s.thr[1]) and lq >= 95:
            if s.since is None: s.since = now - .25
            if now - s.since >= s.hold - .01: s.since = now; return max(p - 1, 0)
        else: s.since = None
        return p
class Oracle:
    """Knows the last report's true path loss, and keeps the link m dB above the 10% loss point."""
    def __init__(s, l, m): s.l = l; s.m = m
    def step(s, now, p, rep):
        if rep is None: return p
        return next((i for i, g in enumerate(STEPS) if s.true - g + s.m <= s.l.k10), TOP)
class Fixed:
    def __init__(s, l, p=TOP): s.p = p
    def step(s, now, p, rep): return s.p
def scenario(name, l):
    """-> list of (path loss(t), interference(t), wobble, seconds)"""
    k = l.k10; const = lambda v: (lambda t: v); spots = range(-6, 13, 3)          # dB relative to the 10 mW range limit
    if name == "steady": return [(const(k + x), const(0), 5, 100) for x in spots]
    if name.startswith("wobble"): return [(const(k + x), const(0), float(name[6:]), 100) for x in spots]
    if name == "interference": return [(const(k + x), lambda t: 15 if t % 30 > 15 else 0, 3, 100) for x in range(-21, 1, 3)]
    if name == "flight": return [(lambda t: k + 14 - 45 * abs(1 - max(t - 20, 0) / 60), const(0), 3, 140)] * 5
    if name == "drop": return [(lambda t, x=x: k + x + (15 if t % 30 > 20 else 0), const(0), 1, 110) for x in (-15, -10, -5, 0, 3)]
def run(l, rule, loss, intf, wobble, secs, dt):
    """dt: seconds between LinkStats. The link itself always moves in steps of 1/16 to 1/4 s."""
    sub = min(dt, .25); per = max(round(dt / sub), 1); a = math.exp(-sub); b = wobble * math.sqrt(1 - a * a)
    p = 2; f = 0; lost = tot = out = 0; pw = 0.; ch = 0; n = max(l.hz * sub, 1); w = collections.deque(); wn = 0; frac = 0
    for i in range(int(secs / sub)):
        now = (i + 1) * sub; f = a * f + random.gauss(0, b); at = loss(now) + f - STEPS[p]; bad = at + intf(now)
        pk = l.pok(bad); frac += n; c = int(frac); frac -= c; c = min(c, 100)
        good = c if pk >= .9995 else 0 if pk <= .0005 else sum(random.random() < pk for _ in range(c))
        w.append((c, good)); wn += c
        while wn - w[0][0] >= 100: wn -= w.popleft()[0]
        rep = None
        if i % per == per - 1: rep = (l.rssi(at), min(100, round(100 * sum(g for _, g in w) / wn)), l.snr4(bad))
        if now > 20: lost += 1 - pk; tot += 1; out += pk < .5; pw += 10 ** (STEPS[p] / 10 + 1)
        rule.true = loss(now) + f + intf(now); q = rule.step(now, p, rep); ch += q != p and now > 20; p = q
    return lost, tot, out, pw, ch, (secs - 20) / 60
def score(l, mk, names, dt=.25, seed=1):
    """-> {scenario: (% packets lost, % of time over half lost, mean mW, power changes a minute)}"""
    r = {}
    for nm in names:
        random.seed(seed); s = [0] * 6
        for sc in scenario(nm, l): s = [x + y for x, y in zip(s, run(l, mk(l), *sc, dt))]
        r[nm] = (100 * s[0] / s[1], 100 * s[2] / s[1], s[3] / s[1], s[4] / s[5])
    return r
ALL = ("steady", "interference", "flight", "drop")
LORA = [("lr1121", b, r) for b in SF for r in SF[b] if (b, r) != ("2.4GHz", "50Hz")] + [("sx127x-br1", "915MHz", r) for r in ("200Hz", "100Hz_Full", "D50Hz", "100Hz", "50Hz", "25Hz")]
FSK = [("lr1121", "2.4GHz", r) for r in ("K1000", "DK500", "DK250")] + [("lr1121", "915MHz", "K1000_Full")]
SNRT = {5: (2, 6), 6: (0, 3), 7: (-1, 3), 8: (-3, 1), 9: (-4, 0)}
TUNED = dict(kup=1, kdn=1, gate=21, hold=2, lqup=90)      # a good compromise found by "tune"
RULES = {"max power": Fixed, "current": Current, "current tuned": lambda l: Current(l, **TUNED), "current +floor": lambda l: Current(l, floor=21), "proposed 15/21": Proposed,
         "literal rule 8": lambda l: Proposed(l, literal=True), "hybrid 9 + SF": lambda l: Proposed(l, 9, SNRT),
         "proposed 9/15": lambda l: Proposed(l, 9), "SNR+LQ only": lambda l: Proposed(l, None), "SNR+LQ per SF": lambda l: Proposed(l, None, SNRT),
         "RSSI+LQ only": lambda l: Proposed(l, 15, usesnr=False), "oracle 6": lambda l: Oracle(l, 6), "oracle 10": lambda l: Oracle(l, 10)}
def job(a):
    key, rn, kw, names, dt = a[:5]; l = Link(*key, **kw); mk = RULES[rn] if isinstance(rn, str) else (lambda l: Current(l, **dict(rn)))
    return a, score(l, mk, names, dt, a[5] if len(a) > 5 else 1)
def pool(rows, names, sel=lambda k: True):
    v = [r for (key, *_), r in rows if sel(key)]
    return {nm: [st.fmean(x[nm][i] for x in v) for i in range(4)] for nm in names}
dbm = lambda mw: 10 * math.log10(mw)
def table(rows, names, rules, sel=lambda k: True):
    print(f"  {'':16}" + "".join(f"| {n:^29}" for n in names)); print(f"  {'':16}" + "| lost%  >half%   dBm   chg/min " * len(names))
    for rn in rules:
        p = pool([r for r in rows if r[0][1] == rn], names, sel)
        print(f"  {rn:16}" + "".join(f"| {p[n][0]:5.2f}  {p[n][1]:5.2f}  {dbm(p[n][2]):5.1f}  {p[n][3]:5.1f}   " for n in names))
if __name__ == "__main__":
    with multiprocessing.Pool(8) as mp:
        go = lambda jobs: mp.map(job, jobs, 1)
        if sys.argv[1] == "main":
            rows = go([(k, rn, {}, ALL, .25) for k in LORA + FSK for rn in RULES])
            for title, sel in (("LoRa, LR1121", lambda k: k in LORA and k[0] == "lr1121"), ("LoRa, SX127x", lambda k: k[0] == "sx127x-br1"), ("FSK, LR1121", lambda k: k in FSK)):
                print(title); table(rows, ALL, RULES, sel)
        if sys.argv[1] == "tune":
            random.seed(5); sub = [LORA[i] for i in (0, 2, 5, 9, 11, 13, 16, 18)]; nm = ("steady", "interference", "drop")
            c = [dict(kup=random.choice((0, .25, .5, 1, 2, 3.25)), kdn=random.choice((0, .5, 1, 1.5, 2, 3)), gate=random.choice((21, 27, None)), hold=random.choice((0, .5, 1, 2, 4)),
                 diff=random.choice((5, 10, 20)), lqup=random.choice((85, 90, 95, 98)), floor=None) for _ in range(150)] + [{}, dict(table=True), dict(table=True, gate=None, hold=1, lqup=95), dict(floor=21), dict(floor=21, gate=None, hold=1, lqup=95)]
            ids = [tuple(sorted(x.items())) for x in c]; rows = go([(k, i, {}, nm, .25) for i in ids for k in sub] + [(k, "proposed 15/21", {}, nm, .25) for k in sub] + [(k, "SNR+LQ per SF", {}, nm, .25) for k in sub])
            by = collections.defaultdict(list)
            for r in rows: by[r[0][1]].append(r)
            res = []
            for i, v in by.items():
                p = pool(v, nm); res.append((st.fmean(p[n][0] for n in nm), dbm(st.fmean(p[n][2] for n in nm)), st.fmean(p[n][3] for n in nm), i))
            res.sort(key=lambda x: x[0]); best = 99; print("lost%  dBm  chg/min   (those not beaten on both loss and power, then named ones)")
            for r in res:
                if r[1] < best - .05: best = r[1]; print(f"{r[0]:5.2f} {r[1]:5.1f} {r[2]:6.1f}  {r[3] if isinstance(r[3], str) else dict(r[3])}")
            print("--"); [print(f"{r[0]:5.2f} {r[1]:5.1f} {r[2]:6.1f}  {r[3] if isinstance(r[3], str) else dict(r[3])}") for r in res if isinstance(r[3], str) or len(r[3]) < 7]
        if sys.argv[1] == "checks":
            C = ("current", "current +floor", "current tuned", "proposed 15/21", "literal rule 8", "SNR+LQ per SF", "hybrid 9 + SF")
            sub = [LORA[i] for i in (0, 2, 3, 5, 7, 9, 11, 12, 13, 15, 16, 18)]; nm = ("steady", "interference", "drop")
            def grid(title, cases, rules, keys):
                """cases: {label: (link options, scenarios, dt)}. Shows % packets lost @ mean dBm / changes a minute."""
                rows = go([(k, r, kw, n, dt) for kw, n, dt in cases.values() for r in rules for k in keys]); i = 0
                print(title); cell = {}
                for c, (kw, n, dt) in cases.items():
                    for r in rules:
                        p = pool(rows[i:i + len(keys)], n); i += len(keys)
                        cell[r, c] = f"{st.fmean(p[x][0] for x in n):5.2f}% {dbm(st.fmean(p[x][2] for x in n)):4.1f} /{st.fmean(p[x][3] for x in n):4.0f}"
                print(f"  {'':16}" + "".join(f"| {c:^17}" for c in cases)); [print(f"  {r:16}" + "".join(f"| {cell[r, c]:17}" for c in cases)) for r in rules]
            grid("Fading, LoRa", {f"{w} dB": ({}, (f"wobble{w}",), .25) for w in (0.5, 2, 5, 8)}, C, sub)
            grid("Time between LinkStats, LoRa", {f"{d} s": ({}, nm, d) for d in (.0625, .25, .5, 1)}, C, sub)
            grid("RSSI error, LoRa", {f"{b:+} dB": (dict(bias=b), nm, .25) for b in (-10, 0, 12)}, C, sub)
            grid("RSSI error, 2.4 GHz FSK", {f"{b:+} dB": (dict(bias=b), nm, .25) for b in (0, 6, 12)}, ("max power", "current", "proposed 15/21"), FSK[:3])
            grid("SX127x RSSI wrap, 25Hz", {"wraps": (dict(wrap=True), nm, .25), "fixed": ({}, nm, .25)}, C, [LORA[-1]])
        if sys.argv[1] == "seeds":
            print("All LoRa, LinkStats every 0.5 s, 5 random seeds: % packets lost (lowest-highest seed) @ mean dBm")
            R = ("max power", "current", "current +floor", "current tuned", "proposed 15/21", "hybrid 9 + SF", "SNR+LQ per SF")
            jobs = [(k, r, {}, ALL, .5, sd) for r in R for sd in range(1, 6) for k in LORA]; rows = go(jobs); print(f"  {'':16}" + "".join(f"| {n:^22}" for n in ALL))
            for r in R:
                p = [pool([x for x in rows if x[0][1] == r and x[0][5] == sd], ALL) for sd in range(1, 6)]
                print(f"  {r:16}" + "".join(f"| {st.fmean(q[n][0] for q in p):4.2f} ({min(q[n][0] for q in p):4.2f}-{max(q[n][0] for q in p):4.2f}) @{dbm(st.fmean(q[n][2] for q in p)):4.1f} " for n in ALL))
