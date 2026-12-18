# Keep today's dynamic power algorithm, or replace it?

2026-12-31. Uses the [LR1121](analysis-lr1121.md), [SX127x](analysis-sx127x-br1.md) and [SX1280](analysis-sx1280-rp3.md)
sweeps. Reproduce with `compare.py main | tune | checks | seeds`.

## Verdict

**Replace the LoRa rules with the [proposal's](../dynamic-power-proposal.md) fixed thresholds.**
They needed one fix, now in the proposal (see problem 1).
Tuning removes most of today's packet loss, but not the cause. For a small fix to a current release, one extra
condition is enough: only step down when RSSI margin is at least 21 dB.

The FSK rules are already close to the proposal. Their problem is RSSI accuracy, which neither algorithm solves.

## Comparison

All 19 clean LoRa sweeps, LinkStats every 0.5 s, 5 random seeds. Each cell is % of packets lost @ mean power in dBm.

| | Steady path, 5 dB fading | 15 dB interference bursts | Flight out and back | Sudden 15 dB drops |
|---|---|---|---|---|
| Always 1 W | 0.55 @ 30.0 | 0.13 @ 30.0 | 0.02 @ 30.0 | 0.09 @ 30.0 |
| **Today** | 2.77 @ 25.7 | 1.30 @ 23.6 | 0.68 @ 20.9 | 1.53 @ 23.9 |
| Today + margin floor | 0.69 @ 28.0 | 0.41 @ 25.5 | 0.18 @ 24.8 | 0.25 @ 27.9 |
| Today, constants tuned | 0.69 @ 27.8 | 0.52 @ 26.2 | 0.02 @ 25.5 | 0.88 @ 26.1 |
| **Proposed, 15/21 dB margin** | 0.56 @ 29.7 | 0.13 @ 27.0 | 0.03 @ 27.0 | 0.10 @ 28.7 |
| Proposed, 9/15 dB margin, SNR per SF | 0.56 @ 28.8 | 0.33 @ 25.6 | 0.02 @ 25.6 | 0.37 @ 27.4 |
| SNR and LQ only, SNR per SF | 0.69 @ 27.0 | 0.76 @ 24.8 | 0.03 @ 23.4 | 1.32 @ 25.1 |

The proposal loses about as few packets as always running 1 W. Mean power is high because the tests sit near the range limit.

* **Margin floor:** today's rules, but a step down also needs RSSI margin of at least 21 dB.
* **Tuned:** sigma multipliers 1 up and 1 down (from 3.25 and 0.5), 2 s between down steps, LQ fallback at 90. Picked from 150
  random settings, on the same data it is judged on, so this flatters it.
* **SNR per SF:** up/down at +2/+6, 0/+3, -1/+3, -3/+1 and -4/0 dB for SF5 to SF9.

## Why tuning isn't enough

* **The down threshold follows the link.** It is the recent mean plus half a sigma, so there is always a report good enough to
  step down. With only 0.5 dB of fading, today's rules still lose 1.4% of packets, and every other option loses none.
* **It depends on how often LinkStats arrive.** From 0.06 to 1 s apart, the tuned version goes from 0.24% to 1.17% lost. The
  proposal goes from 0.25% to 0.31%.

## What the receivers have in common

| | Spread across receivers and rates |
|---|---|
| RSSI margin < 15 dB, warning before 10% loss | 11 to 26 dB (clean sweeps) |
| SNR at 10% loss | SF5 about -3, SF6 -3.5 to -7, SF7 -7 to -8.5, SF8 -9 to -11, SF9 -11 to -14.5 |
| Best SNR | 4 dB (SX127x SF6) to 15 dB (LR1121 SF8) |

* **SNR gives the more consistent warning,** because it depends mostly on spreading factor. Its ceiling varies by chip, so the
  down threshold has to stay low, as the proposal has it.
* **RSSI margin is what covers sudden drops.** SNR alone uses about 3 dB less power, but loses 1.3% rather than 0.1% there.
* **RSSI errors change the proposal's cost more than its safety on LoRa.** Reading 12 dB high, as the SX1280 does against the LR1121, loss
  goes from 0.25% to 0.47% at 2 dB less power. The margin floor patch does worse: 0.43% to 1.65%.

## Problems to fix

1. **The proposal's rule 8 stopped power coming down (fixed 2026-12-31).** It restarted the 1 s down timer on any 250 ms tick with no LinkStats. With
   data telemetry queued, LinkStats come about every 512 ms, so the timer never finishes. In the simulation, power never came
   down at 0.5 s or 1 s spacing. A tick with no LinkStats now holds power and leaves the timer running (rule 9). The "proposed" rows
   above include this fix.
2. **SX127x RSSI wrap.** At 25Hz it takes today's rules from 2.8% to 4.1% lost. The proposal's SNR check on the overload
   rule makes it harmless (0.13% either way).
3. **2.4 GHz FSK has little real margin.** The LR1121 is protected only because its RSSI reads about 11 dB low. If it read
   12 dB higher, loss would go from about 0.5% to 1.1-1.3% under either algorithm, against 0.25% at 1 W. Correct the K1000 and
   DK sensitivity in the table (-103 dBm, measured about -91) or use a larger margin.

## Limits

* This is a simulation on bench data. Fading, interference and power steps are assumed, and telemetry always arrives, so
  the blind and disconnected rules are not tested. Compare the options with each other: don't read the figures as flight results.
* **The SX1280 isn't in the comparison.** Its run leaked, so only its strong-signal SNR and RSSI are used. FLRC has no clean
  data at all. A clean SX1280 run is the main gap.
* One receiver per chip, and no diversity or Gemini. The LR2021 has not been tested as a receiver.
