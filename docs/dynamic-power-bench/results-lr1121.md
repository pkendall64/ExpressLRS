# LR1121 receiver: attenuator bench results

> The full sweeps of 2026-12-28 replace these loss points and suggested thresholds: see
> [analysis-lr1121.md](analysis-lr1121.md).

Measured 2026-12-27 for the [dynamic power proposal](../dynamic-power-proposal.md). One receiver, one run per
rate, with a repeat at 500 Hz. Treat the figures as good to a few dB, not as a specification.

## Setup

| | |
|---|---|
| Receiver | RadioMaster XR4 (dual LR1121), configured as a **single radio** on the wired port. PA/LNA on the 2.4 GHz path, 12 dB LNA gain |
| TX | RadioMaster Nomad2 (LR2021), `dynamic-power` build `e312cb`, FCC915/ISM2G |
| TX settings | 2.4 GHz, 10 mW, dynamic power off, telemetry 1:32, switch mode Wide |
| RF path | Fully wired, no antennas: TX, variable attenuator (0 to 95 dB), coax, 40 dB pad, RX |
| Readings | Uplink stats from telemetry, read at the TX over USB with `step_test.py` |

"Att" is the variable attenuator only: the 40 dB pad is always in line and isn't included.

**TX output is about −1.5 to −0.5 dBm.** The 10 mW entry in `power_values_dual` is set to −39, in 0.5 dB steps. The
original −18 measured 9 to 10 dBm on a Siglent spectrum analyzer, and −39 is 10.5 dB below that, calculated rather than
measured. With the pad, about −40.5 to −41.5 dBm should reach the receiver at 0 dB, before cable loss. The receiver
reported −40 to −41 dBm on LoRa and −44 dBm on K1000.

## Summary

10% loss points are interpolated between steps. "Up at" is where RSSI reaches the table sensitivity + 15 dB.

| Rate | Table sensitivity | Up at | 10% loss at | Room | RSSI at 10% loss | SNR at 10% loss | Best SNR |
|---|---|---|---|---|---|---|---|
| K1000 | −103 dBm | 36 dB | 50.3 dB | **14 dB** | −102 dBm | – | – |
| LoRa 500 Hz | −105 dBm | 43 dB | 66 dB | **23 dB** | −109 dBm | −2 dB | 7.0 dB |
| LoRa 250 Hz | −108 dBm | 46 dB | 69 dB | **23 dB** | −110 dBm | −4 dB | 9.2 dB |
| LoRa 150 Hz | −112 dBm | 50 dB | 71 dB | **21 dB** | −110 dBm | −5 dB | 11.0 dB |
| LoRa 50 Hz | −115 dBm | 53 dB | 74 dB | **21 dB** | −110 dBm | −7 dB | 11.0 dB |

**Drift:** the 500 Hz repeat, 13 minutes later, moved the 10% loss point by about 0.3 dB. RSSI was within about 1 dB.

## Findings

* **The 15 dB up-margin has room at every rate.** K1000 is the tightest, at 14 dB.
* **LQ gives K1000 almost no warning.** It fell from 97% to 77% in 1 dB, and to 25% after 3 dB. There is no SNR on
  this rate, so the RSSI margin is its only early trigger.
* **"SNR below 0" is late at 500 Hz.** SNR 0 is only about 2 dB of SNR above the 10% loss point there, against about
  7 dB at 50 Hz.
* **RSSI is not linear at strong levels.** It reads progressively lower between about 3 and 12 dB of attenuation
  (reported −44 to −59 dBm). After that it tracks the attenuator with a constant offset of 6 to 8 dB, down to about
  −102 dBm. The downlink didn't show this, so the attenuator isn't the cause. The thresholds are all below that region.
* **RSSI bottoms out at about −110 dBm on LoRa.** At 150 and 50 Hz it never reaches the table sensitivity, so the link
  is failing while the RSSI margin still reads 2 to 5 dB.
* **K1000 reaches 10% loss about 16 dB earlier than LoRa 500 Hz,** though the table puts them 2 dB apart. The margin
  still works because weak K1000 signals also read low.

## Suggested thresholds

From this receiver only, to be checked against other chips. The TX picks thresholds from its own table and doesn't know
which chip the receiver has.

* **RSSI margins:** keep 15 dB up and 21 dB down.
* **SNR up:** about 5 dB above the 10% loss point, so roughly +3, +1, 0 and −2 dB at 500, 250, 150 and 50 Hz.
* **SNR down:** +4 dB is reachable at every rate, but needs to be about +6 dB at 500 Hz to stay clear of +3 up.

## Limits of the data

* **Some leakage remains.** At 500 Hz and 95 dB, LQ was 8% rather than 0. LoRa LQ also flattens beyond about 70 dB.
  The 50 Hz loss point, and possibly the 150 Hz one, may be a little optimistic.
* **`LOST` rows** ended with LQ 0. Their RSSI is the last value received before the link dropped, not a measurement.
* **Single radio only:** no diversity gain, and no interference or fading on a wired link.
* **Not tested:** 900 MHz, 333 Hz Full, 100 Hz Full, DK250 and DK500. This receiver doesn't support FLRC.

## Measurements

RSSI in dBm, SNR in dB, LQ in %. "LQ min" is the lowest single report in the step.

### LoRa 500 Hz, first run

14:27, 5 s per step after a 4 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -40.0 | 100.0 | 100 | 7.0 | -23.1 | 21 |
| 20.0 | -67.0 | 100.0 | 100 | 7.0 | -43.0 | 20 |
| 40.0 | -87.0 | 100.0 | 100 | 7.0 | -63.9 | 21 |
| 45.0 | -92.1 | 100.0 | 100 | 7.0 | -67.9 | 21 |
| 50.0 | -97.0 | 100.0 | 99 | 6.0 | -72.5 | 20 |
| 55.0 | -102.0 | 100.0 | 100 | 4.0 | -77.0 | 21 |
| 58.0 | -104.5 | 99.6 | 96 | 2.8 | -80.2 | 21 |
| 60.0 | -106.0 | 100.0 | 99 | 1.6 | -82.8 | 20 |
| 62.0 | -107.1 | 99.9 | 99 | 0.0 | -84.5 | 21 |
| 64.0 | -108.4 | 99.0 | 96 | -0.6 | -85.4 | 21 |
| 66.0 | -109.2 | 95.0 | 86 | -1.8 | -88.3 | 20 |
| 68.0 | -109.6 | 68.8 | 57 | -2.7 | -89.3 | 21 |
| 70.0 | -109.6 | 44.0 | 31 | -2.2 | -89.3 | 21 |
| 73.0 | -109.3 | 34.5 | 26 | -2.5 | -93.0 | 20 |

### LoRa 500 Hz, repeat

14:40, 5 s per step after a 4 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -40.6 | 100.0 | 100 | 7.0 | -23.7 | 21 |
| 40.0 | -88.0 | 100.0 | 100 | 7.0 | -63.6 | 21 |
| 55.0 | -102.2 | 99.8 | 95 | 4.0 | -77.3 | 20 |
| 60.0 | -106.3 | 99.2 | 96 | 0.9 | -82.1 | 21 |
| 64.0 | -108.8 | 99.0 | 95 | -0.8 | -86.2 | 21 |
| 66.0 | -109.2 | 91.2 | 83 | -2.2 | -86.9 | 20 |
| 68.0 | -109.6 | 61.0 | 41 | -2.3 | -89.5 | 21 |
| 70.0 | -109.3 | 40.4 | 30 | -2.4 | -92.7 | 21 |
| 0.0 | -40.8 | 100.0 | 100 | 7.0 | -23.6 | 21 |

### LoRa 250 Hz

14:32, 5 s per step after a 4 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -41.0 | 100.0 | 100 | 9.2 | -23.2 | 21 |
| 20.0 | -67.0 | 100.0 | 100 | 9.2 | -43.0 | 20 |
| 40.0 | -87.3 | 100.0 | 100 | 9.0 | -63.9 | 21 |
| 45.0 | -92.0 | 100.0 | 100 | 9.0 | -67.1 | 21 |
| 50.0 | -97.0 | 100.0 | 100 | 7.8 | -72.5 | 20 |
| 55.0 | -102.0 | 100.0 | 100 | 5.0 | -77.4 | 21 |
| 60.0 | -106.1 | 100.0 | 100 | 1.9 | -82.6 | 21 |
| 62.0 | -107.2 | 100.0 | 100 | 0.3 | -84.0 | 20 |
| 64.0 | -108.1 | 99.7 | 99 | -0.1 | -86.1 | 21 |
| 66.0 | -109.0 | 99.9 | 99 | -1.8 | -87.7 | 21 |
| 68.0 | -109.8 | 98.2 | 95 | -3.4 | -88.9 | 20 |
| 70.0 | -110.0 | 84.9 | 68 | -4.3 | -91.5 | 21 |
| 72.0 | -110.1 | 71.0 | 53 | -4.5 | -94.4 | 21 |
| 75.0 | -110.1 | 48.9 | 39 | -4.5 | -94.8 | 20 |

### LoRa 150 Hz

14:41, 5 s per step after a 5 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -41.3 | 100.0 | 100 | 11.0 | -23.5 | 21 |
| 20.0 | -67.0 | 100.0 | 100 | 11.0 | -43.0 | 21 |
| 40.0 | -87.4 | 100.0 | 100 | 10.0 | -64.0 | 21 |
| 50.0 | -97.0 | 100.0 | 100 | 8.0 | -72.8 | 21 |
| 55.0 | -102.0 | 100.0 | 100 | 5.8 | -77.1 | 21 |
| 60.0 | -106.0 | 100.0 | 100 | 2.0 | -82.6 | 21 |
| 64.0 | -108.4 | 100.0 | 100 | -0.2 | -85.6 | 21 |
| 66.0 | -109.1 | 99.7 | 99 | -2.1 | -88.3 | 21 |
| 68.0 | -109.7 | 99.9 | 99 | -3.5 | -89.8 | 21 |
| 70.0 | -110.1 | 98.5 | 97 | -4.8 | -91.7 | 21 |
| 72.0 | -110.2 | 84.7 | 67 | -5.5 | -93.3 | 21 |
| 75.0 | -110.4 | 71.3 | 55 | -6.0 | -95.1 | 21 |
| 78.0 | -110.5 | 59.7 | 49 | -6.4 | -96.1 | 21 |
| 0.0 | -41.2 | 100.0 | 100 | 11.0 | -23.5 | 21 |

### LoRa 50 Hz

14:46, 10 s per step after a 7 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -41.3 | 100.0 | 100 | 11.0 | -24.0 | 41 |
| 20.0 | -68.0 | 100.0 | 100 | 11.0 | -43.0 | 42 |
| 40.0 | -88.0 | 100.0 | 100 | 11.0 | -64.1 | 41 |
| 50.0 | -97.8 | 100.0 | 100 | 8.0 | -73.8 | 42 |
| 55.0 | -102.1 | 100.0 | 100 | 5.0 | -77.5 | 41 |
| 60.0 | -106.0 | 100.0 | 100 | 1.6 | -82.6 | 42 |
| 65.0 | -109.0 | 100.0 | 100 | -1.6 | -87.5 | 41 |
| 68.0 | -109.7 | 100.0 | 100 | -3.9 | -90.8 | 42 |
| 70.0 | -110.0 | 100.0 | 100 | -5.6 | -92.7 | 41 |
| 72.0 | -110.2 | 97.4 | 92 | -6.7 | -94.3 | 41 |
| 75.0 | -110.4 | 83.6 | 76 | -7.4 | -96.9 | 42 |
| 78.0 | -111.0 | 75.0 | 69 | -8.0 | -97.1 | 41 |
| 82.0 | -111.0 | 57.9 | 55 | -8.2 | -99.3 | 42 |
| 0.0 | -41.1 | 100.0 | 100 | 11.0 | -24.0 | 41 |

### K1000, coarse

14:29, 5 s per step after a 4 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | Downlink RSSI | Samples |
|---|---|---|---|---|---|
| 0.0 | -44.0 | 100.0 | 100 | -26.3 | 21 |
| 20.0 | -72.0 | 100.0 | 100 | -45.6 | 20 |
| 40.0 | -92.0 | 100.0 | 100 | -66.6 | 21 |
| 45.0 | -97.0 | 99.9 | 99 | -72.0 | 21 |
| 50.0 | -102.0 | 98.1 | 95 | -76.5 | 20 |
| 55.0 | -107.0 | 12.6 | 6 | -80.5 | 21 |
| 58.0 | -110.1 | 10.2 | 5 | -82.6 | 21 |
| 60.0 | -111.7 | 7.8 | 2 | -85.3 | 20 |
| 62.0 | -112.6 | 6.6 | 2 | -87.9 | 21 |
| 64.0 | -113.0 | 4.1 | 2 | -87.9 | 21 |
| 66.0 | -113.5 | 2.2 | 0 | -91.8 | 20 |
| 68.0 | LOST (stale -114.0) | 0.0 | 0 | -89.0 | 21 |
| 70.0 | LOST (stale -114.0) | 0.0 | 0 | -89.0 | 21 |
| 73.0 | LOST (stale -114.0) | 0.0 | 0 | -89.0 | 21 |

### K1000, fine

14:44, 5 s per step after a 4 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | Downlink RSSI | Samples |
|---|---|---|---|---|---|
| 0.0 | -44.0 | 100.0 | 100 | -26.7 | 21 |
| 48.0 | -100.1 | 99.8 | 98 | -75.2 | 20 |
| 50.0 | -102.0 | 96.8 | 92 | -76.4 | 21 |
| 51.0 | -103.0 | 76.9 | 69 | -77.3 | 21 |
| 52.0 | -104.0 | 48.6 | 44 | -77.8 | 20 |
| 53.0 | -105.0 | 24.9 | 19 | -78.6 | 21 |
| 54.0 | -106.0 | 13.6 | 7 | -79.1 | 21 |
| 55.0 | -107.0 | 12.8 | 6 | -80.8 | 20 |
| 0.0 | -44.0 | 100.0 | 100 | -26.3 | 21 |

### LoRa 250 Hz, 0 to 20 dB in fine steps

About 14:36, 3 s per step after a 3.5 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -41.0 | 100.0 | 100 | 9.3 | -23.2 | 13 |
| 3.0 | -44.0 | 100.0 | 100 | 10.0 | -26.5 | 13 |
| 6.0 | -48.0 | 100.0 | 100 | 10.0 | -29.0 | 13 |
| 8.0 | -52.3 | 100.0 | 100 | 9.3 | -31.3 | 13 |
| 10.0 | -56.1 | 100.0 | 100 | 9.2 | -33.1 | 12 |
| 12.0 | -58.6 | 100.0 | 100 | 9.3 | -35.0 | 12 |
| 14.0 | -60.9 | 100.0 | 100 | 9.2 | -36.8 | 12 |
| 17.0 | -64.0 | 100.0 | 100 | 9.4 | -39.8 | 12 |
| 20.0 | -67.0 | 100.0 | 100 | 9.3 | -43.0 | 12 |

### LoRa 500 Hz, leak check

Before the sweeps, 5 s per step after a 5 s settle.

| Att (dB) | RSSI | LQ mean | LQ min | SNR | Downlink RSSI | Samples |
|---|---|---|---|---|---|---|
| 0.0 | -40.0 | 100.0 | 100 | 7.0 | -23.0 | 21 |
| 60.0 | -105.9 | 99.5 | 93 | 1.4 | -82.4 | 21 |
| 95.0 | -110.0 | 7.8 | 2 | -4.6 | -93.9 | 21 |
| 0.0 | -40.1 | 100.0 | 100 | 7.0 | -23.1 | 21 |
