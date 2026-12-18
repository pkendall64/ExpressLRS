# Dynamic power bench: handover

State of the attenuator bench as of 2026-12-18, so the work can carry on on another computer once a better
shield (second microwave or a tin for the TX) is available.

Related documents, one level up:

* `../dynamic-power-proposal.md`: analysis of the current algorithm and the proposed replacement.
* `../dynamic-power-experiments.md`: the experiment plan (E0–E6) these measurements feed.

## Where we are

* The laptop drives the TX module over USB with CRSF and reads the link stats back. No handset input is needed,
  but the handset is still powering the module.
* The programmable attenuator is under laptop control.
* With the RX in a microwave, uplink RSSI follows the attenuator cleanly from about −27 dBm to about −84 dBm
  (0–50 dB of attenuation).
* **Blocker:** RF leaking from the TX end (module, handset, cables) reaches the RX directly and keeps the link
  up at about **−91 dBm** whatever the attenuation. LQ never drops below about 95 % at K1000, so no rate can be
  swept to failure yet.
  * K1000 needs the floor about 12 dB lower (rated −103 dBm).
  * LoRa needs it about 25 dB lower (−105 to −115 dBm).

## Next step

Shield the TX end:

1. Power the TX module from a battery or bench supply instead of the handset. The laptop already sends the RC
   frames, so the handset is only a power source, and a large radiator.
2. Put the module in a closed tin (or a second microwave), with only the coax to the attenuator and the USB
   cable coming out. Clip a ferrite onto the USB cable right at the tin.
3. Re-run the step test. A clean result is uplink LQ falling to 0 before 95 dB.

When the floor is low enough, switch to LoRa rates (500 Hz, then 150 Hz, then 50 Hz) and start the sweeps
in `../dynamic-power-experiments.md`.

## Hardware

| Item | Details |
|---|---|
| TX module | RM Nomad2 X-Band, LR2021. Running a build from the `lr1121-short-tx` branch, commit `05e237`, FCC915/ISM |
| Receiver | Dual-band LR-series diversity receiver (two RSSI values) |
| Attenuator | AliExpress "9k-6GHz V3", 0–95.25 dB in 0.25 dB steps |
| Fixed pad | 40 dB, good quality. **Leave it out**: it lowers the wanted signal but not the leak |
| Shield | Microwave oven, unplugged, door closed on the coax |

## Setup

```
TX module ── attenuator ── long coax ── TX antenna  ┐ inside the microwave,
   │ USB (CRSF)     │ USB                    RX ──── ┘ RX on a power bank
 laptop ────────────┘
```

* The coax runs **after** the attenuator, so the cable into the other room carries only the attenuated signal.
* The TX antenna is inside the microwave with the RX. At 0 dB the signal is very strong (about −27 dBm uplink,
  −10 dBm downlink).

### Temporary changes to the TX hardware file

Put these back before any normal use, and before the power-step test (E2):

* **`radio_nss_2` removed**, so the module runs single-radio. Before this it transmitted on one radio and
  listened on both, so downlink RSSI never followed the attenuator. Firmware: `isDualRadio()` in
  `src/src/common.cpp`.
* **Ports swapped**: the attenuator is on radio 1's port and a 50 Ω load is on the other.
* **First `power_values_dual` entry (10 mW) changed from −18 to −39.** The units are 0.5 dBm at the LR2021
  chip, so this is −19.5 dBm, the driver's minimum (`LR2021_POWER_MIN_HF_PA`). This lowers the real output by
  10.5 dB, and the leak with it. At −18 the output measured 9 to 10 dBm on a Siglent spectrum analyzer, so −39
  gives about −1.5 to −0.5 dBm. The menu still shows 10 mW.

### TX settings during the tests

* 2.4 GHz, K1000 (FSK), telemetry 1:32, 10 mW, dynamic power off.
* Antenna mode was Ant 2 before the single-radio change.
* Read them all with `read_tx_settings.py` (below).

## Results so far

All runs at K1000, 10 mW, 5 s per step, read at the TX. RSSI is the uplink for receiver antenna 1 / 2.

| Setup | 0 dB RSSI | Tracks the attenuator to | Floor | LQ at floor | Downlink |
|---|---|---|---|---|---|
| RX 3 m away, same room | −36 | 30 dB | −81 | about 90 % | not attenuated |
| Load on the second port, RX in another room | −70 | 30 dB | about −105 | 25–65 % (drifts) | not attenuated |
| TX antenna moved to the RX's room | −50 | 40 dB | −92 / −99 | about 75 % | not attenuated |
| Single radio, ports swapped | −53 | 40 dB | −92 / −100 | 70–90 % | follows to −75 |
| RX and antenna in the microwave | −20 | 60 dB | −88 | about 95 % | follows to −80 |
| + 40 dB pad on the module side | −72 | 10 dB | −86 | about 95 % | |
| + pad, power −39 | −80 | 10 dB | −93 | about 96 % | |
| No pad, power −39, door closed better | −27 | 50 dB (−84) | −91 | 95–98 % | levels off at −62 |

What this established:

* **The leak doesn't go through the attenuator.** The 40 dB pad didn't move the floor. With the coax unplugged
  at the attenuator, the link stayed up at about −86 dBm.
* **Distance and TX power don't change the ratio** between the wanted signal and the leak. Both come from the
  same module, so they scale together. Lowering power only moves the whole window down.
* **The usable window is about 60–65 dB** in the best setup. That's enough now for:
  * RSSI linearity per receiver, about −30 to −85 dBm.
  * The highest SNR each chip reports on LoRa rates at strong signal (0–40 dB of attenuation).
* **Leak floors drift by a few dB** as people and cables move. Near a mode's sensitivity limit that swings LQ
  widely, for example 25 % to 65 % between runs.
* **The downlink is about 15–20 dB stronger than the uplink.** The receiver's telemetry power is above the TX's
  10 mW, and its own hardware file sets it.

## Interfaces

### Attenuator

* macOS port `/dev/cu.usbmodem3391339534341`, an STM32 virtual COM port at 115200 baud.
* Set: `att-DDD.DD\r\n`, for example `att-030.00\r\n` for 30 dB.
* It replies `attOK` to anything starting with `att`, even out-of-range values, and it can't report its
  setting. Keep values within 0–95.25 dB in the script and check the display.
* It ignores `*IDN?`, `help`, and the `wv03000` format other cheap units use.

### TX module (CRSF over USB)

* macOS port `/dev/cu.usbserial-31130`, a CP2102N, at **460800** baud (the `airport-uart-baud` default).
* **Opening the port resets the ESP32**, and it needs about 3 s before it answers settings requests.
* It sends link stats (0x14) by itself, but they stay zero until it receives RC channel frames (0x16).
  Send RC frames with sync byte `0xEE` every 4 ms: sticks centred (992), switches low (172), so disarmed.
  It links within about 0.5 s.
* Link stats from the TX carry RSSI as **signed** bytes. The receiver's CRSF output sends them as positive
  values (−dBm).
* Settings requests (ping 0x28, parameter read 0x2C) only get an answer with sync byte **`0xC8`**.
  Use dest 0xEE, origin 0xEA.
* With the handset plugged in, the TX also sends radio timing frames (0x3A) to 0xEA.

### Receiver

* Normal firmware: CRSF at 420000 on its UART, with RC frames and link stats about 10 per second.
* Not needed during the sweeps, because its stats come back through the TX.
* The `DEBUG_RCVR_LINKSTATS` build gives per-packet loss later.

### Python

* pyserial is in the PlatformIO environment: `~/.platformio/penv/bin/python`. The system `python3` didn't
  have it. On the new computer, any Python with pyserial works.
* Port names will differ on another computer: list them with `ls /dev/cu.*` and pass them as arguments.

## Scripts in this folder

Copied from the session's scratch area. They're bench tools, not part of the firmware build.

| Script | Use |
|---|---|
| `step_test.py` | The main test. Sends RC frames to the TX, steps the attenuator, and prints mean uplink RSSI per antenna, LQ (mean, minimum and last), SNR, antenna 0 share, and downlink RSSI/LQ, plus the rate and power from the last sample. Usage: `step_test.py <tx_port> <steps> <seconds_per_step> [att_port] [settle_seconds]`, for example `step_test.py /dev/cu.usbserial-31130 0,10,20,30,40,50,60,70,80,95,0 5`. It waits 5 s after each change before recording, because the TX repeats its last link stats for up to 3 s after a disconnect. `LOST` marks steps that ended with LQ 0. It sets the attenuator back to 0 at the end. |
| `read_tx_settings.py` | Reads every TX setting over CRSF, without writing any. Usage: `read_tx_settings.py <tx_port>`. |
| `read_rx_crsf.py` | Decodes a receiver's CRSF output: frame counts and link stats. Usage: `read_rx_crsf.py <rx_port> <seconds>`. |
| `attenuator.py` | Sends raw commands to the attenuator. Usage: `attenuator.py <att_port> 'att-030.00\r\n'`. |

Rate numbers in the output are the `expresslrs_RFrates_e` values from `src/include/common.h`, for example
36 = `RATE_FSK_2G4_1000HZ` (K1000).

## Still to write

From the experiments plan:

* **Sweep runner.** Finer steps (1 dB, 0.5 dB through the loss point), longer dwell, CSV output per sample with
  a timestamp and the attenuation.
* **Analysis.** Per-step summaries, finding the loss point, the RSSI slope against attenuation, and SNR against
  RSSI.
* **Rule replay.** Run the logged link stats through the current and proposed dynamic power rules.
