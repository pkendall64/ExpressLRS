# Runs the current and proposed dynamic power rules in a closed loop on measured sweep_csv.py data.
# Usage: replay.py <chip_dir>     e.g. replay.py data/lr1121
# Path loss is given as the attenuator setting that has the same effect at 10 mW. One report every 0.25 s, armed, 1 W max.
# Assumed, not measured: nominal power steps, the fading model, and interference as a pure loss of SNR with RSSI unchanged.
import collections, math, multiprocessing, os, random, statistics as st, sys
from analyse import TABLE, load, cross
STEPS = [0, 4, 7, 10, 14, 17, 20]      # 10, 25, 50, 100, 250, 500, 1000 mW, in dB above 10 mW
SF5 = {"500Hz", "333Hz_Full", "200Hz_Full"}; SF5_900 = {"250Hz", "200Hz_Full"}
class Link:
    def __init__(s, path): s.d = load(path); s.top = max(s.d)
    def row(s, att):
        a = min(max(att, 0), s.top); k = int(a) + (random.random() < a % 1)
        r = s.d[min(k, s.top)]; i = random.randrange(len(r["lq"]))
        return r["rssi1"][i], r["lq"][i], r["snr"][i]
    def report(s, att, interference):
        rssi = s.row(att)[0]; _, lq, snr = s.row(att + interference)
        # The log holds whole dB, rounded toward zero. Put back the quarter dB steps the firmware sees.
        q = random.randrange(4); return rssi, lq, snr * 4 + (q if snr > 0 else -q if snr < 0 else random.randrange(-3, 4))
class Current:                          # DynamicPower_Update(), without the parts for lost telemetry
    def __init__(s, t): s.t = t; s.avg = 100 << 16; s.win = collections.deque(maxlen=48); s.rs = []
    def step(s, p, rssi, lq, snr):
        top = len(STEPS) - 1; start = p; avg = s.avg >> 16; s.avg = (7 * s.avg + (int(lq) << 16)) // 8
        if avg - lq >= 20 or lq <= 50: return top
        if len(s.t) == 1:
            s.rs.append(rssi)
            if len(s.rs) >= 5:
                m = st.mean(s.rs); s.rs = []
                if m < s.t[0] + 15: p = min(p + 1, top)
                elif m > s.t[0] + 21 and avg >= 95: p = max(p - 1, 0)
        else:
            up, dn = s.t[1] * 4, s.t[2] * 4
            if lq >= 99: s.win.append(snr)
            if len(s.win) == 48:
                m, sd = st.mean(s.win), st.stdev(s.win); k = 13 if lq >= 100 else max(13 - (100 - lq) * 12 // 15, 1)
                dn = int(m + sd / 2); up = min(int(m - sd * k / 4), dn - 4)
            head = top - p
            if snr >= dn and avg >= 95: p = max(p - 1, 0)
            bad = rssi <= s.t[0] + 21 or avg <= 95
            while snr <= up and head > 0 and bad: p = min(p + 1, top); snr += 8; head -= 1
        return p + 1 if start < top and p == start and lq <= 85 else p
class Proposed:                         # section 4.3 of the proposal
    def __init__(s, t, up=0, dn=4, margin=15): s.t = t; s.up = up; s.dn = dn; s.m = margin; s.good = 0
    def step(s, p, rssi, lq, snr):
        top = len(STEPS) - 1; margin = rssi - s.t[0]; snr /= 4; lora = len(s.t) > 1
        if lq < 50: s.good = 0; return top
        n = max(math.ceil((s.m - margin) / 3), math.ceil((s.up - snr) / 3) if lora else 0, 2 if lq < 80 else 1 if lq < 95 else 0)
        if n > 0: s.good = 0; return min(p + n, top)
        if margin >= s.m + 6 and (not lora or snr >= s.dn) and lq >= 95:
            s.good += 1
            if s.good >= 4: s.good = 0; return max(p - 1, 0)
        else: s.good = 0
        return p
def run(link, rule, loss, secs, fade=0, interference=0):
    p = 2; f = 0; lqs = []; pw = []; ch = 0
    for i in range(int(secs * 4)):
        f = .78 * f + random.gauss(0, fade * .626)       # correlated over about 1 s
        rssi, lq, snr = link.report(loss(i / 4) + f - STEPS[p], interference)
        if i >= 80: lqs.append(lq); pw.append(STEPS[p])  # leave out the first 20 s
        q = rule.step(p, rssi, lq, snr); ch += q != p; p = q
    return lqs, pw, ch / secs * 60
def options(a):
    """Compares margins, and an SF5 SNR threshold, with 5 dB of wobble. Pooled over the spots; first seed set to match."""
    base, band, rate = a; t = TABLE[band][rate]; link = Link(os.path.join(base, band, rate + ".csv")); ks = list(link.d)
    k10 = cross(ks, [st.mean(link.d[k]["lq"]) for k in ks], 90); out = []
    sf5 = rate in (SF5 if band == "2.4GHz" else SF5_900)
    rules = {"now": lambda: Current(t)} | {f"{m}/{m + 6}": lambda m=m: Proposed(t, margin=m) for m in (15, 12, 9, 6)}
    if sf5: rules |= {f"{m}/{m + 6} SNR+2/+6": lambda m=m: Proposed(t, 2, 6, m) for m in (15, 9)}
    for intf in (0, 15):
        for rn, mk in rules.items():
            random.seed(2); L, P = [], []
            for x in range(0, 29, 4):
                for _ in range(3):
                    l, p, _c = run(link, mk(), lambda s: k10 - 20 - intf + x, 120, 5, intf); L += l; P += p
            out.append((intf, rn, 100 * sum(v < 95 for v in L) / len(L), 100 * sum(v < 70 for v in L) / len(L), 10 * math.log10(st.mean(10 ** (v / 10) for v in P)) + 10))
    return band, rate, out
def job(a):
    base, band, rate = a; t = TABLE[band][rate]; link = Link(os.path.join(base, band, rate + ".csv")); random.seed(1)
    ks = list(link.d); k10 = cross(ks, [st.mean(link.d[k]["lq"]) for k in ks], 90); out = []
    sf5 = (rate in SF5) if band == "2.4GHz" else rate in SF5_900
    rules = {"current": lambda: Current(t), "proposed": lambda: Proposed(t)}
    if sf5: rules["prop +2/+6"] = lambda: Proposed(t, 2, 6)
    # Flight: 60 s going out to 2 dB inside the range limit at full power, 60 s back.
    edge = k10 + 20 - 2; fly = lambda s: edge - 40 + 40 * (1 - abs(max(s - 20, 0) - 60) / 60)
    tests = {"steady 0dB wobble": (None, 0, 0), "steady 3dB wobble": (None, 3, 0), "flight 3dB wobble": (fly, 3, 0), "steady 15dB interf": (None, 3, 15), "sudden 15dB fade": ("drop", 1, 0)}
    for tn, (shape, fade, intf) in tests.items():
        for rn, mk in rules.items():
            L, P, C = [], [], []
            # Steady tests: path losses from easy to 8 dB inside full power range.
            spots = [k10 - 20 - intf + x for x in range(0, 33, 4)] if shape is None or shape == "drop" else [0] * 6
            for s in spots:
                f = shape if callable(shape) else (lambda x, s=s: s - 15 + (15 if x > 40 else 0)) if shape == "drop" else (lambda x, s=s: s)
                l, p, c = run(link, mk(), f, 140 if callable(shape) else 90, fade, intf); L += l; P += p; C.append(c)
            out.append((tn, rn, 100 * sum(x < 95 for x in L) / len(L), 100 * sum(x < 70 for x in L) / len(L), 10 * math.log10(st.mean(10 ** (x / 10) for x in P)) + 10, st.mean(C)))
    return band, rate, out
if __name__ == "__main__":
    jobs = [(sys.argv[1], b, r) for b in TABLE for r in TABLE[b] if os.path.exists(os.path.join(sys.argv[1], b, r + ".csv"))]
    with multiprocessing.Pool(4) as pool: res = pool.map(job, jobs, 1); opts = pool.map(options, jobs, 1)
    for tn in dict.fromkeys(o[0] for o in res[0][2]):
        print(f"\n{tn}: % of time LQ<95 / LQ<70, mean power dBm, power changes per minute")
        for band, rate, out in res:
            print(f"  {band + ' ' + rate:20}" + "".join(f" | {rn:10} {a:5.1f} /{b:5.1f} {p:5.1f}dBm {c:5.1f}" for t, rn, a, b, p, c in out if t == tn))
    for intf in (0, 15):
        print(f"\nRSSI margin up/down options, 5 dB wobble, {intf} dB interference: % of time LQ<95 / LQ<70 @ mean dBm")
        for band, rate, out in opts:
            print(f"  {band + ' ' + rate:20}" + "".join(f" | {rn} {a:.1f}/{b:.1f} @{p:.1f}" for i, rn, a, b, p in out if i == intf))
