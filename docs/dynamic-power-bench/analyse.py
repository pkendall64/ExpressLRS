# Summarises sweep_csv.py results against the dynamic power rules in ../dynamic-power-proposal.md.
# Usage: analyse.py <chip_dir>     e.g. analyse.py data/lr1121
import collections, csv, glob, os, statistics as st, sys
# Table sensitivity (dBm) and current SNR up/down thresholds (dB), from the LR2021 TX table in src/src/common.cpp.
TABLE = {"2.4GHz": {"K1000": (-103,), "DK500": (-103,), "DK250": (-103,), "500Hz": (-105, 5, 9.5), "333Hz_Full": (-105, 5, 9.5),
         "250Hz": (-108, 3, 9.5), "150Hz": (-112, 0, 8.5), "100Hz_Full": (-112, 0, 8.5), "50Hz": (-115, -1, 6.5),
         "F1000": (-104,), "F500": (-104,), "D500": (-104,), "D250": (-104,)},
         "915MHz": {"K1000_Full": (-101,), "250Hz": (-111, 1, 3), "200Hz_Full": (-111, 1, 3), "200Hz": (-112, 1, 3),
         "100Hz_Full": (-112, 1, 3), "D50Hz": (-112, 1, 3), "100Hz": (-117, 1, 2.5), "50Hz": (-120, -1, 1.5), "25Hz": (-123, -3, .5)}}
# Signal at the receiver at 0 dB: about -1 dBm out on 2.4 GHz, +1 dBm on 900 MHz, less the 40 dB pad. Calculated, not measured.
P0 = {"2.4GHz": -41, "915MHz": -39}
def load(path):
    d = collections.defaultdict(list)
    for r in csv.DictReader(open(path)):
        if r["settled"] == "1": d[int(r["att_db"])].append(r)
    return {k: {c: [float(r[c]) for r in v] for c in ("rssi1", "lq", "snr", "dl_lq")} for k, v in sorted(d.items())}
def cross(ks, ys, level):
    """First attenuation where the falling series y drops through level, interpolated."""
    for a, b, ya, yb in zip(ks, ks[1:], ys, ys[1:]):
        if a >= 2 and ya >= level > yb: return a + (ya - level) / (ya - yb)
def slope(xs, ys):
    mx, my = st.mean(xs), st.mean(ys)
    return sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
if __name__ == "__main__":
    f = lambda v, n=1: "  -  " if v is None else f"{v:5.{n}f}"
    print("All positions are attenuator dB. room = dB from the trigger to 10% loss. dBm = calculated signal at 10% loss.")
    print(f"{'rate':22} table  dBm@10% RSSI@10% SNR@10% | margin<15 room | SNR<0 room | SNR<+4 room | LQ<95 room | margin<21 | SNRmax SNRsd | RSSIslope SNRslope")
    for band in TABLE:
        for rate, t in TABLE[band].items():
            p = os.path.join(sys.argv[1], band, rate + ".csv")
            if not os.path.exists(p): continue
            d = load(p); ks = list(d); m = {c: [st.mean(d[k][c]) for k in ks] for c in ("rssi1", "lq", "snr")}
            k10 = cross(ks, m["lq"], 90); at = lambda c: m[c][int(k10)] + (k10 % 1) * (m[c][int(k10) + 1] - m[c][int(k10)])
            lora = len(t) > 1
            pts = [cross(ks, m["rssi1"], t[0] + 15), cross(ks, m["snr"], 0) if lora else None, cross(ks, m["snr"], 4) if lora else None, cross(ks, m["lq"], 95)]
            room = lambda v: f"{f(v)} {f(None if v is None else k10 - v)}"
            seg = [i for i, k in enumerate(ks) if k10 - 25 <= k <= k10 - 5]
            sseg = [i for i, k in enumerate(ks) if k10 - 6 <= k <= k10 + 1]
            print(f"{band + ' ' + rate:22} {t[0]:5} {P0[band] - k10:8.1f} {at('rssi1'):8.1f} {f(at('snr') if lora else None):>7} | " + " | ".join(map(room, pts)) +
                  f" | {f(cross(ks, m['rssi1'], t[0] + 21))} | {max(m['snr']):5.1f} {st.mean(st.pstdev(d[k]['snr']) for k in ks if k < k10):5.2f} | "
                  f"{slope([ks[i] for i in seg], [m['rssi1'][i] for i in seg]):6.2f} {f(slope([ks[i] for i in sseg], [m['snr'][i] for i in sseg]) if lora else None, 2)}")
