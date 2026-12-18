# LR1121 receiver: what the sweeps say about the dynamic power proposal

2026-12-28. Tests the rules in [the proposal](../dynamic-power-proposal.md) against `data/lr1121` (18 rates, 1 dB steps).
One receiver, a RadioMaster XR4 with one radio disabled, fully wired. Its 2.4 GHz path has a PA/LNA with 12 dB of LNA
gain. Reproduce with `analyse.py data/lr1121` and `replay.py data/lr1121`.

## Conclusions

1. **The proposed rules hold up on this receiver.** In the replay they cut the time LoRa spends below LQ 95 from about
   2-4% to 0.3% or less with 5 dB of signal wobble. The cost is about 4-6 dB more average power, over path losses
   weighted towards long range.
2. **Give SF5 its own SNR thresholds: +2 up, +6 down.** At 0/+4, SF5 gets only about 3 dB of warning, against 6 dB or more on
   the other rates. +6 is near the ceiling: the 500 Hz rate tops out at 7 dB.
3. **Keep the RSSI margin at 15/21 dB, at least for FSK.** LoRa could go as low as 9/15 dB with no loss of LQ in the replay
   and 1-2 dB less power, but only if SF5 has the thresholds above. The
   [SX1280 run](analysis-sx1280-rp3.md) has since ruled that out: its RSSI reads about 12 dB higher.
4. **K1000 and the DK rates have no defence against interference.** They have no SNR, so only LQ reacts. Neither rule
   set helped.

## Warning before the link fails

Attenuation (dB) between each trigger and 10% loss. SNR is logged in whole dB rounded toward zero, so SNR < 0 here
means about -1 or lower: the firmware would react up to 1 dB sooner.

| Rate | SF | 10% loss at | RSSI margin < 15 | SNR < 0 | LQ < 95 | SNR at loss | Best SNR |
|---|---|---|---|---|---|---|---|
| 2.4 K1000 | - | 49.9 | 13.9 | - | 0.5 | - | - |
| 2.4 DK500 | - | 50.9 | 14.9 | - | 0.5 | - | - |
| 2.4 DK250 | - | 51.5 | 15.5 | - | 0.3 | - | - |
| 2.4 500Hz | 5 | 64.3 | 21.3 | **3.3** | 0.5 | -2.8 | 7.0 |
| 2.4 333Hz Full | 5 | 64.6 | 21.6 | **3.6** | 0.5 | -2.9 | 7.2 |
| 2.4 250Hz | 6 | 66.9 | 21.4 | 5.9 | 0.7 | -5.3 | 10.0 |
| 2.4 150Hz | 7 | 68.4 | 19.4 | 7.4 | 1.3 | -7.3 | 11.0 |
| 2.4 100Hz Full | 7 | 68.1 | 18.9 | 7.1 | 1.4 | -7.3 | 11.7 |
| 2.4 50Hz | 8 | 69.6 | 17.6 | 8.6 | 0.6 | -9.1 | 11.2 |
| 900 K1000 Full | - | 65.1 | 22.1 | - | 0.2 | - | - |
| 900 250Hz | 5 | 76.4 | 17.1 | **3.4** | 0.3 | -3.4 | 8.2 |
| 900 200Hz Full | 5 | 76.3 | 16.8 | **3.3** | 0.3 | -3.3 | 8.0 |
| 900 200Hz | 6 | 79.2 | 19.2 | 6.2 | 0.3 | -6.2 | 11.0 |
| 900 100Hz Full | 6 | 79.3 | 19.3 | 6.3 | 0.3 | -6.3 | 11.0 |
| 900 D50Hz | 6 | 80.2 | 20.2 | 7.2 | 0.1 | -7.2 | 11.0 |
| 900 100Hz | 7 | 81.4 | 15.4 | 8.4 | 0.2 | -8.5 | 13.0 |
| 900 50Hz | 8 | 83.1 | 14.1 | 10.1 | 0.6 | -11.0 | 15.0 |
| 900 25Hz | 9 | 85.5 | 11.5 | 13.5 | 0.3 | -14.5 | 10.0 |

* **LQ is not an early warning on any rate.** LQ < 95 comes 1.4 dB or less before 10% loss.
* **RSSI margin is the first trigger everywhere except 900 MHz 25Hz,** where SNR gets there first.

## The proposal's questions

| | Answer for this receiver |
|---|---|
| Q1 Loss point | SNR at 10% loss is within about 2 dB of the Semtech limits in the proposal. |
| Q2 Margin tracks SNR? | Near the limit, SNR falls 1.0-1.2 dB per dB on SF6 and up, 0.7-0.8 on SF5. RSSI flattens there, so the two disagree by a few dB. |
| Q3 Is +4 dB SNR reachable? | Yes, on every LoRa rate. Best is 7.0 to 15 dB. |
| Q5 Is RSSI linear? | About 1 dB per dB over the range the thresholds use, but it bottoms out near -110 dBm on LoRa. At 900 MHz 25Hz the margin still reads 13 dB when the link fails, so RSSI alone would add only one step. |
| Q8 FSK SNR | 0 throughout. FLRC not tested: this receiver doesn't support it. |

Q4 (power steps), Q6 (real interference) and Q7 (downlink) still need their own tests.

## Replay

Both rule sets run in a closed loop on the measured curves, 1 W maximum, one report every 0.25 s. Each cell is time below
LQ 95, then mean power, with 5 dB of wobble.

| Rate | Current | Proposed 15/21 | Current, 15 dB interference | Proposed, 15 dB interference | Proposed + SF5 +2/+6 |
|---|---|---|---|---|---|
| 2.4 K1000 | 0.1%, 25.5 dBm | 0.1%, 26.5 dBm | 3.2%, 23.5 dBm | 3.4%, 21.4 dBm | - |
| 2.4 500Hz | 2.8%, 22.0 dBm | 0.1%, 28.2 dBm | 2.9%, 21.9 dBm | 0.2%, 23.3 dBm | 0.2%, 23.6 dBm |
| 2.4 150Hz | 4.1%, 21.6 dBm | 0.2%, 27.7 dBm | 4.0%, 21.6 dBm | 0.3%, 24.0 dBm | - |
| 900 250Hz | 2.8%, 22.7 dBm | 0.1%, 27.4 dBm | 2.7%, 22.3 dBm | **0.7%**, 22.3 dBm | **0.2%**, 23.1 dBm |
| 900 200Hz | 2.7%, 22.5 dBm | 0.0%, 27.6 dBm | 2.6%, 22.4 dBm | 0.2%, 23.5 dBm | - |
| 900 50Hz | 3.7%, 22.1 dBm | 0.3%, 26.3 dBm | 3.6%, 22.5 dBm | 0.2%, 25.1 dBm | - |

* **The current LoRa rules hunt.** Even on a steady link they change power about 16-25 times a minute, against about once for
  the proposal. They walk power down until LQ drops, then jump up: the behaviour in #3776 and #3908.
* **FSK barely changes,** because the current FSK rules already use a fixed 15/21 dB RSSI margin.

## Limits

* The replay assumes nominal power steps, a simple fading model, and interference as a loss of SNR with RSSI unchanged.
  Use it to compare rules, not to predict flight results. It doesn't model lost telemetry.
* 2.4 GHz LoRa loss points may be a few dB out from remaining leakage, 50Hz most of all. The thresholds above are reached
  well before that matters, except SNR < 0.
* **2.4 GHz FSK sensitivity looks about 12 dB worse than the table.** K1000 fails at a calculated -91 dBm against -103 in
  the table. 900 MHz K1000 Full fails at about -104 against -101. The RSSI margin still works because RSSI reads about
  11 dB low there. A receiver whose RSSI reads correctly could get only a few dB of warning.
* **The 2.4 GHz results are for the chip plus its 12 dB LNA,** not a bare LR1121. The firmware doesn't correct reported
  RSSI for the LNA: `power_lna_gain` is only used as the LBT threshold offset. An LNA makes the chip see a stronger
  signal, so it doesn't explain the low FSK RSSI or the early K1000 loss above. A receiver without an LNA should read
  lower RSSI and lose the link at a stronger input. Calculated input levels here are at the antenna port, before the LNA.
* The TX uses its own chip's table and can't tell which chip the receiver has.
