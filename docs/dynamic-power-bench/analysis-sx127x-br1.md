# SX127x receiver (BR1): what the sweep says about the dynamic power proposal

2026-12-31. Tests the rules in [the proposal](../dynamic-power-proposal.md) against `data/sx127x-br1` (6 rates at 915 MHz,
1 dB steps). One receiver, a RadioMaster BR1 (one SX127x), fully wired. 10 mW, telemetry 1:32. Reproduce with
`analyse.py data/sx127x-br1` and `replay.py data/sx127x-br1`. Same TX and 40 dB pad as the [LR1121 run](analysis-lr1121.md).

The run is clean: every rate lost the link completely, and 10% loss came within 4 dB of the table sensitivity.

## Conclusions

1. **Firmware bug: at the range limit, RSSI wraps to 0 and the TX lowers power.** See below. It affects today's firmware, with
   dynamic power on or off, mainly at 25Hz.
2. **SF6 needs a lower "SNR down": +3, not +4.** 200Hz tops out at 4 dB and sometimes reports 3. In the replay, +4 left power
   stuck above minimum on 4 of 21 easy path losses, and +3 on none, with no loss of LQ. SF7 and up can keep +4.
3. **The up thresholds work.** SNR < 0 comes 4.5-11.5 dB before 10% loss, and margin < 15 dB comes 19-26 dB before.
4. **RSSI reads low, so this receiver uses more power than it needs.** It is safe, but not efficient.

## The RSSI wrap

| 25Hz, attenuation | Reported RSSI | LQ | SNR |
|---|---|---|---|
| 75 dB | -125 | 100 | -5.7 |
| 77 dB | -127, some 0 | 100 | -7.5 |
| 79 dB | 0 to -15 | 100 | -9.5 |
| 81 dB | 0 | 83 | -11.0 |
| 83 dB | 0 | 32 | -12.0 |

* `SX127xDriver::GetLastPacketStats()` adds the negative SNR to an `int8_t` RSSI. Below -128 dBm it wraps to a large positive
  number, and `getRFlinkInfo()` in `rx_main.cpp` clamps anything positive to 0.
* `DynamicPower_Update()` reads RSSI >= -5 as overload and drops one power step per report. That check runs before the
  "dynamic power off" return, so fixed power is affected too.
* It would hit when the link is weakest: here RSSI started reaching 0 about 4 dB before 10% loss on 25Hz. 50Hz showed it at one step, 81 dB,
  after the link had started failing. The other rates never got that low.
* The reported RSSI is seen in the data and the rest is read from the code. The power drop itself was not observed: the bench
  ran at 10 mW, which has no lower step here.
* Fix: do the sum in `int16_t` and limit it to -127, the lowest value the 7-bit telemetry field can carry. Receivers with
  older firmware will still send 0, so the TX should also ignore "overload" when SNR is negative.

## Results

Attenuation in dB. SNR is logged in whole dB rounded toward zero. "Best SNR" is the highest average at any step.

| Rate | SF | 10% loss at | Calculated input there | Table | Margin < 15 warning | SNR < 0 warning | SNR at loss | Best SNR | Best SNR, LR1121 |
|---|---|---|---|---|---|---|---|---|---|
| 200Hz | 6 | 71.6 | -110.6 | -112 | 22.6 | 4.6 | -3.6 | **4.0** | 11.0 |
| 100Hz Full | 6 | 71.5 | -110.5 | -112 | 19.1 | 4.5 | -3.5 | 4.9 | 11.0 |
| D50Hz | 6 | 74.0 | -113.0 | -112 | 25.0 | 8.0 | -5.0 | 4.8 | 11.0 |
| 100Hz | 7 | 76.2 | -115.2 | -117 | 22.2 | 8.2 | -7.3 | 6.0 | 13.0 |
| 50Hz | 8 | 78.3 | -117.3 | -120 | 21.6 | 10.3 | -9.7 | 7.7 | 15.0 |
| 25Hz | 9 | 80.5 | -119.5 | -123 | 26.5 | 11.5 | -10.7 | 8.0 | 10.0 |

* RSSI averages 6-24 dB below the calculated input from 0 to 40 dB, depending on the rate, and changes by only 0.8-0.9 dB per dB near the
  thresholds. The datasheet warns that packet RSSI is not linear above -100 dBm.
* The LR1121 lost the link 5-8 dB later at the same rates, more than the 3-3.5 dB Semtech quotes.

## Replay

Time below LQ 95, then mean power, with 5 dB of wobble.

| Rate | Current | Proposed 15/21 | Current, 15 dB interference | Proposed, 15 dB interference |
|---|---|---|---|---|
| 200Hz | 3.7%, 21.3 dBm | 0.3%, 28.4 dBm | 3.8%, 21.4 dBm | 0.2%, 25.8 dBm |
| 100Hz | 2.9%, 22.5 dBm | 0.1%, 28.4 dBm | 2.8%, 22.3 dBm | 0.1%, 25.5 dBm |
| 50Hz | 2.7%, 22.2 dBm | 0.2%, 28.4 dBm | 2.7%, 22.2 dBm | 0.3%, 25.5 dBm |
| 25Hz | 2.9%, 22.1 dBm | 0.1%, 29.1 dBm | 2.7%, 22.0 dBm | 0.1%, 26.2 dBm |

* These runs use the original +4 for SNR down. With +3 on SF6 (3 dB wobble), LQ stayed the same. Under interference, power changes rose from
  2-5 to about 12 a minute, still well below the current rules' 30-40.
* The replay leaves out the overload rule, so it doesn't show the effect of the RSSI wrap on 25Hz.
* It has the same limits as the LR1121 replay: assumed fading, interference and power steps.
