# SX1280 receiver (RP3): what the sweep says about the dynamic power proposal

2026-12-31. Tests the rules in [the proposal](../dynamic-power-proposal.md) against `data/sx1280-rp3` (10 rates on 2.4 GHz,
1 dB steps). One receiver, a RadioMaster RP3 (one SX1280, 12 dB LNA), fully wired, set to one antenna. 10 mW, telemetry
1:32. Reproduce with `analyse.py data/sx1280-rp3`. The [LR1121 run](analysis-lr1121.md) used the same TX and 40 dB pad.

> **The loss points are not reliable.** TX signal leaked around the attenuator: all six LoRa rates still had a link at
> 95 dB, with LQ worst at 63-68 dB and better again beyond that. The leak was about as strong as the wired signal near
> 60 dB, which is where every rate starts to fail. Results up to about 45 dB are sound. Repeat the run with better
> shielding before using anything marked *leaky*. No replay was run, because it needs clean loss curves.

## Conclusions

1. **SF5 "SNR down" at +6 works on this receiver.** Every report at 0-40 dB was at least 8 dB on both SF5 rates.
2. **The current 9.5 dB SF5 down threshold is never reached,** as reported in #3174 and #3283.
3. **Don't go below a 15/21 dB RSSI margin.** RSSI reads about 12 dB higher than on the LR1121 receiver for the same
   input, so the margin rule reacts about 11 dB later. A 9/15 dB margin looked safe on the LR1121, but would leave little
   warning here.
4. **FLRC may get only 4-7 dB of warning** from the 15 dB margin *(leaky)*. It has no SNR to fall back on, so it most needs a
   clean repeat.

## Strong signal (0-40 dB, sound)

| Rate | SF | Best SNR, RP3 | Best SNR, LR1121 | SNR down needed |
|---|---|---|---|---|
| 500Hz | 5 | 8.2 | 7.0 | 6 |
| 333Hz Full | 5 | 9.0 | 7.2 | 6 |
| 250Hz | 6 | 11.0 | 10.0 | 4 |
| 150Hz | 7 | 13.0 | 11.0 | 4 |
| 100Hz Full | 7 | 13.8 | 11.7 | 4 |
| 50Hz | 8 | 13.0 | 11.2 | 4 |

| 500Hz | RP3 | LR1121 |
|---|---|---|
| RSSI minus calculated input | +7 dB | -5 dB |
| Margin < 21 dB from | 48 dB | 37 dB |
| Margin < 15 dB from | 54 dB | 43 dB |

* RSSI is linear: 1.02-1.06 dB per dB from 0 to 48 dB.
* The RSSI difference is not explained by the LNA, since both receivers have one with 12 dB of gain. Chip calibration
  (#3708) or losses on the boards could account for it. The calculated input level could be off by a few dB, but by the
  same amount for both.
* FLRC reports SNR 0 throughout, as expected.

## Near the limit (*leaky*)

| Rate | 10% loss at | Margin < 15 | Warning |
|---|---|---|---|
| F1000 | 57.3 | 53.0 | 4.3 |
| F500 | 57.2 | 52.8 | 4.4 |
| D500 | 58.6 | 52.9 | 5.7 |
| D250 | 60.1 | 52.9 | 7.2 |

* A clean run would probably show later loss and so more warning, because the leak interferes with the wired signal.
* LoRa reached 10% loss at 58-61 dB, 6-8 dB earlier than the LR1121. Don't read that as poorer sensitivity.
* Taken as an accidental interference test, both SF5 rates reached 10% loss with SNR still at about +0.5. "SNR < 0" came
  1-2 dB *after* that point, and "SNR < +2" 1-2 dB before it. That supports +2 over 0 for SF5, though a delayed copy of the TX's own
  signal is not typical interference.
