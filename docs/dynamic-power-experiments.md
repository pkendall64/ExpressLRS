# Dynamic power: experiments to inform the design

Companion to [dynamic-power-proposal.md](dynamic-power-proposal.md). The proposal rests on a few
assumptions that we have not measured. This plan measures them on the bench, using a programmable
attenuator (0–95.25 dB) as the variable, with a walking test only as a final realism check.

## 1. What we need to find out

| # | Question | Why the design needs it |
|---|---|---|
| Q1 | At the point where LQ starts to drop, what are RSSI and SNR, per RX chip and mode? | Checks `RXsensitivity` per rate, and the up threshold "RSSI 15 dB above sensitivity". Also checks the LoRa SNR decode limit per SF. |
| Q2 | Does margin = RSSI − sensitivity track SNR − limit (slope 1) when there is no interference? | The core assumption of proposal section 4.1: one margin number for all chips. |
| Q3 | What is the highest SNR each chip reports at close range, per rate? | The down rule needs SNR ≥ +4 dB to be reachable on every chip and rate. |
| Q4 | How big is each TX power step really, per TX module? | The "3 dB per step" sizing, and the 6 dB and 4 dB gaps that prevent oscillation. |
| Q5 | Is RSSI accurate (1 dB per dB) and consistent between chips? | Going down now relies on RSSI (SX127x non-linearity, LR1121 calibration #3708, LNA receivers). |
| Q6 | With interference, does SNR fall below 0 while RSSI stays high, and does more power bring LQ back? | The "SNR < 0 → up" rule (#3776). |
| Q7 | How far apart are the uplink and downlink loss points for a 10 mW-telemetry RX? | How often the TX is blind while the uplink is still fine (#3893). |
| Q8 | Do FLRC and GFSK really report SNR 0 over the air? | The rules ignore SNR on those modes. |

## 2. Why the attenuator changes the method

With fixed power steps of 3–4 dB as the only variable, every answer above is coarse, and RSSI has to be
trusted to measure the steps. With a programmable attenuator:

* **The sweep is the attenuator**, in 0.5–1 dB steps, at fixed TX power and fixed geometry. Nothing moves, so
  multipath is constant, and the sweep can be scripted and left to run.
* **It is an independent ruler.** Attenuation is known, so:
  * **RSSI accuracy (Q5):** RSSI should fall exactly 1 dB per dB of attenuation. The slope and any bends
    show each chip's linearity and calibration, without trusting RSSI.
  * **Power step sizes (Q4):** find the attenuation that gives 10 % packet loss at each TX power level. The
    difference between levels is the real step size, measured by the link itself, not by RSSI.
* **It is bidirectional**, so it attenuates the downlink by the same amount. The uplink and downlink loss
  points (Q7) then come out directly as two attenuation values.

## 3. Hardware and setup

### Link budget: the attenuator alone is not quite enough

To reach the knee, the total loss between TX and RX must be about TX power − sensitivity. At 10 mW
(+10 dBm) that is 115–133 dB. The attenuator gives 95 dB, plus its insertion loss (a few dB at 2.4 GHz;
measure it once). The rest comes from a short radiated path:

| Mode (sensitivity) | Loss needed at 10 mW | Free-space path at 3 m | Attenuation at the knee |
|---|---|---|---|
| 2.4 GHz 500 Hz (−105 dBm) | ~119 dB | ~50 dB | ~65 dB |
| 2.4 GHz 50 Hz (−115 dBm) | ~129 dB | ~50 dB | ~75 dB |
| 900 MHz 50 Hz (−117 dBm) | ~131 dB | ~41 dB | ~86 dB |
| 900 MHz 25 Hz SX127x (−123 dBm) | ~137 dB | ~41 dB | ~92 dB: too close to the top |

(2 dBi antennas, ~4 dB insertion loss.) The sweep needs about 30 dB above the knee as well, so:

* For 2.4 GHz, 3 m is fine.
* For the most sensitive 900 MHz rates, add a **fixed 20 dB SMA pad** in series, or increase the distance to ~10 m
  (+10 dB).
* Check the attenuator's **maximum input power** (often +20 to +27 dBm) and frequency range (must cover 860–930 MHz
  and 2.4 GHz). Run the TX at 10–25 mW; put the fixed pad *before* the attenuator if higher power is ever needed.

### Recommended arrangement: TX conducted, RX radiated

```
handset ── TX module (in a metal box) ──coax── [20 dB pad] ── programmable attenuator ──coax── TX antenna
                                                                                               ↓ 3 m, fixed, indoors
                                                                               RX antenna ── RX ── USB serial ── laptop
laptop also drives the attenuator (USB), and timestamps both logs
```

* **Leakage is the main risk.** At 100+ dB of isolation, RF escaping from the module's case, the handset
  cable or a poor SMA joint can reach the RX directly and swamp the attenuated path. Put the TX module in a closed
  metal box (a biscuit tin works), with only the coax and the handset cable coming out. Clip a ferrite on
  the handset cable.
* **Leakage check, before every session:** set the attenuator to 10 dB beyond the knee. Packet loss must go to
  ~100 %. If the RX still receives, leakage is present: fix the shielding before taking data.
* Use an **external module with an SMA port** (Nomad, Ranger class). Internal handset modules can't be connected this way.
* **Dual-port modules (Gemini, X-band):** send both ports through a wideband 2-way resistive combiner into the one
  attenuator (6 dB extra loss), or attenuate one port and terminate the other into a 50 Ω load (Gemini then
  only measures one path).
* Fully conducted (RX also on coax and boxed) is more repeatable still. It is worth it only if the radiated
  setup turns out to be noisy; small receivers would need a u.fl pigtail and a second box.
* Indoors, nobody moves during a sweep. Keep the room the same between runs.

### TX modules: the TX chip matters less than you might think

The uplink signal is measured at the **receiver**. So the TX choice mainly matters for:

* **Which modes it can send.** One LR1121 TX (e.g. a Nomad) covers 900 LoRa, 2.4 LoRa, X-band, Gemini and
  2.4 GFSK. FLRC needs an SX1280 or LR2021 TX.
* **Its real power steps (Q4).** These depend on each module's power calibration, so measure every TX
  module you use.
* **The downlink (Q7).** The TX's own receive side sets where telemetry is lost.

Suggested: **one LR1121 TX and one SX1280 TX** (or one LR2021 TX instead of both, if it does
everything you need), each with an SMA port.

### Receivers: one per chip, plus two variants

| RX | Why |
|---|---|
| SX127x 900 (e.g. an R9MM/BetaFPV 900 class RX) | SX127x SNR maximum and RSSI non-linearity |
| SX1280 small, no PA/LNA, 10 mW telemetry (EP1 / BetaFPV Nano class) | The most common RX; the #3893 setup |
| SX1280 with PA/LNA, or true diversity (e.g. Matek R24-D, RP4TD) | LNA inflates RSSI (#1529); diversity SNR fusion |
| LR1121 single (XR1 class) | LR1121 SNR maximum (#3174), RSSI calibration |
| LR1121 Gemini / X-band (XR4 / Xrossband class) | Fused SNR across two radios or bands (#3776, #3908) |
| LR2021 | No data yet |

Use the same antenna model where possible, and mount each RX the same way, in the same spot.

## 4. Firmware and logging

* **Bench firmware, not for flying.** Build the TX and the RX with `-DDEBUG_RCVR_LINKSTATS` (in `user_defines.txt`).
  The RX then writes one line per received packet to its serial port:
  `packetId, antenna, RSSI, LQ, SNR, TXpower, FHSS index, timing offset`.
  * `packetId` is a counter from the TX (it replaces CH1–4), so **gaps are lost packets**. That gives the exact
    packet error rate (PER) without relying on LQ.
  * RSSI is unfiltered, and SNR is the raw ×4 value per packet, not the averaged one.
  * The channels are replaced, so nothing can be armed or flown with this build.
* **True-diversity and Gemini receivers:** also build with `-DDEBUG_RCVR_SIGNAL_STATS`, which logs each radio's RSSI and SNR
  (mean and max) once a second.
* **TX side:** EdgeTX logging at 0.1 s for `TPWR, TRSS, TQly, TSNR, RQly, 1RSS, 2RSS, RSNR, ANT, RFMD`. This
  gives the downlink for Q7.
* **One laptop runs everything:** it sets the attenuator and timestamps every RX log line, so the two line
  up without clock matching. (The EdgeTX log is matched by attenuation step boundaries.)
* **Dynamic power off; set fixed power from Lua.**
* Use an FCC/ISM build, not EU-LBT. LBT changes LQ and skips packets.

## 5. Experiments

All sweeps: dwell **15 s per step** (thousands of packets at most rates; use 30 s at 50 Hz and below),
and sweep **down and back up** to catch drift or hysteresis.

### E0: Calibrate the setup (once per session)

* Measure the attenuator's insertion loss at 0 dB, at 900 MHz and 2.4 GHz (or take it from its data).
* Leakage check (section 3).
* Find the knee for the mode being tested with a quick 2 dB-step sweep, then set the fine sweep around it.

### E1: The full sweep, per RX × mode (Q1, Q2, Q3, Q5, Q8): the main experiment

Fixed TX power (10 or 25 mW). Sweep the attenuator from **the overload edge** (RX RSSI around −20 dBm; never
near −5 dBm) **down to 100 % loss**, in **1 dB steps**, using **0.5 dB steps across the knee**.

From one sweep:

* **RSSI vs attenuation:** should be a straight line with slope −1. The slope and any bends give
  RSSI accuracy and linearity per chip (Q5). Check SX127x above −100 dBm, and the LR1121.
* **SNR vs attenuation:** flat at the chip's maximum at the strong end (Q3), then a slope of −1 toward the knee.
  Where it bends is where SNR starts telling the truth.
* **SNR vs RSSI** in the sloped part: slope 1, offset = the noise floor (Q2).
* **PER vs attenuation:** the attenuation for 1 %, 10 % and 50 % PER. Read off the **RSSI and SNR at those points**:
  the measured sensitivity (compare with `RXsensitivity`) and the measured SNR decode limit per SF (Q1).
* FLRC and GFSK: SNR column should be 0 throughout (Q8).

About 15–25 minutes per sweep, unattended.

### E2: Real power step sizes, per TX module (Q4)

Fixed RX (any well-behaved one), one LoRa mode. For **each TX power level**, run a short 0.5 dB sweep across
the knee and record the attenuation at 10 % PER. The difference between neighbouring levels is the real
step size. It is measured by the link itself, so it does not depend on RSSI accuracy.

Repeat for each TX module, at 2.4 GHz and 900 MHz. About 5 minutes per power level.

### E3: Same signal, different receivers (Q5)

Optional, if E1's RSSI slope looks good on each chip. Put two receivers side by side at the same spot and
log both during one sweep. A constant offset between them is a calibration difference: it moves where each
chip steps power down. Include the LNA receiver: expect RSSI to read high, and check that SNR still tracks.

### E4: Interference (Q6)

Set the attenuator to about 20 dB above the knee (LQ 100). Then:

1. Turn on an interferer close to the RX (outside the attenuated path): a second ELRS TX on the same rate with
   a different binding phrase, then a WiFi AP streaming data.
2. Log 60 s.
3. **Reduce attenuation** 1 dB at a time, which is the same as raising TX power, and record when LQ recovers.

Expect: RSSI unchanged, SNR falling below 0, LQ falling; then LQ recovering as the signal rises.
Run it on SX1280 and LR1121 at 2.4 GHz (150 Hz and 500 Hz).

### E5: Uplink vs downlink loss point (Q7)

Same debug build as E1. LinkStats telemetry still flows to the TX, so the downlink can be measured too. 250 Hz,
TLM 1:64, the 10 mW EP1-class RX. Sweep the attenuator in 1 dB steps, logging the RX serial and EdgeTX together.

Record the attenuation where the downlink is lost (TQly in the EdgeTX log falls, "telemetry lost") and where
the uplink is lost (PER in the RX log). The TX can't report uplink LQ once the downlink is gone, which is why
the RX log is needed here. Because the attenuator affects both directions equally, the
difference in dB *is* the link asymmetry. Repeat with a 100 mW-telemetry RX, and with the TX at higher
power (25, 100 mW) to show how far ahead of the downlink the uplink stays.

### E6: Walking test and normal flights (realism check, last)

Only after E1–E5. Walk away and back on a fixed route with the debug build on the RX, plus EdgeTX on the TX. Then
check whether the proposed rules, run over the real log, would have stepped up before the LQ drops.
Also fly a few normal packs with dynamic power on, using the current firmware, to get "before" logs
for later comparison.

## 6. Test matrix (minimum)

Prioritised so the first day covers what the design depends on most. E1 is unattended once set up, so
the matrix is mostly limited by swapping receivers and reflashing.

| Priority | Mode | Receivers | Experiments |
|---|---|---|---|
| 1 | 2.4 LoRa 500 Hz (SF5) | SX1280, LR1121, LR2021 | E1 |
| 1 | 2.4 LoRa 150 Hz (SF7) | SX1280, LR1121, LR2021 | E1, E4 |
| 1 | – | each TX module | E2 |
| 1 | 2.4 LoRa 250 Hz (SF6) | SX1280 small (10 mW tlm), then a 100 mW-tlm RX | E5 |
| 2 | 900 LoRa 200 Hz (SF6) and 50 Hz (SF8) | SX127x, LR1121, LR2021 | E1 |
| 2 | X-band 150 Hz; Gemini 2.4 | LR1121 Gemini/X-band | E1 |
| 2 | 2.4 LoRa 250 Hz (SF6), 50 Hz (SF8), 333 Hz 8ch | SX1280, LR1121 | E1 |
| 3 | FLRC F1000 / F500 | SX1280, LR2021 | E1 (RSSI only) |
| 3 | 2.4 GFSK | LR1121, LR2021 | E1 (RSSI only) |
| 3 | 900 LoRa 25 Hz (SF9) | SX127x | E1 (needs the 20 dB pad) |
| 3 | 2.4 LoRa 150 Hz | SX1280 PA/LNA RX | E1, E3 |

## 7. What each result decides

| Result | Design decision |
|---|---|
| Measured sensitivity vs `RXsensitivity` (E1) | Correct the table. If chips differ by more than ~3 dB, the 15/21 dB band needs more slack or per-RX handling. |
| SNR at 10 % PER per SF (E1) | Confirms the SNR decode limits. If "SNR < 0" is too close to the limit at SF5, raise that threshold for SF5. |
| SNR vs RSSI slope (E1) | If it isn't ~1 below the top, margin and SNR disagree, and the SNR < 0 rule would fire on clean links. |
| SNR maximum (E1) | If any chip or rate tops out below +5 dB, the down rule needs the "highest reported SNR" fallback. |
| RSSI slope and offsets (E1, E3) | Decides whether RSSI can be trusted for going down as-is, or needs a per-chip correction on the RX. |
| Step sizes (E2) | If steps are much bigger than 4 dB on some module, widen the 6 dB margin band. |
| Interference (E4) | Confirms the SNR < 0 rule, or shows that more power doesn't help (then don't raise power for it). |
| Uplink/downlink gap (E5) | How much blind time is "normal" for small receivers, and how the blind ramp should be timed. |

## 8. Tooling to write

1. **Sweep runner:** sets the attenuator step by step, timestamps and records the RX serial log, and writes
   one CSV per run with the attenuation for every packet line. Needs the attenuator's control interface
   (USB/serial command set).
2. **Analysis:** per attenuation step: PER (from packet-ID gaps), mean/min/max SNR, mean RSSI. Plus the
   summary numbers and plots in section 7 (RSSI vs attenuation, SNR vs attenuation, PER curve).
3. **Rule replay:** run the proposed rules over any log (E6) to show what power they would have chosen.
