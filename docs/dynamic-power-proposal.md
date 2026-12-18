# Dynamic power: analysis of open issues and a simpler algorithm

Status: proposal for review. No code changed yet. Bench-checked on one LR1121 receiver (RadioMaster XR4, 12 dB LNA on 2.4 GHz), 2026-12-28
([analysis](dynamic-power-bench/analysis-lr1121.md)), and partly on one SX1280 receiver (RadioMaster RP3, 12 dB LNA), 2026-12-31
([analysis](dynamic-power-bench/analysis-sx1280-rp3.md)): its strong-signal results are sound, but a signal leak spoiled its loss
points. Also checked on one SX127x receiver (RadioMaster BR1), 2026-12-31 ([analysis](dynamic-power-bench/analysis-sx127x-br1.md)).
LR2021 receivers are still to do. A simulation on the clean LR1121 and SX127x data compares this proposal with today's rules, as they are
and tuned ([analysis](dynamic-power-bench/analysis-algorithm.md), section 4.6).

Open issues covered: [#3776](https://github.com/ExpressLRS/ExpressLRS/issues/3776),
[#3869](https://github.com/ExpressLRS/ExpressLRS/issues/3869),
[#3893](https://github.com/ExpressLRS/ExpressLRS/issues/3893),
[#3908](https://github.com/ExpressLRS/ExpressLRS/issues/3908).
History drawn from the merged PRs and closed issues listed in section 3.

Code: `src/src/dynpower.cpp` (`DynamicPower_Update`), fed from `src/src/tx_main.cpp`
(`LinkStatsFromOta()` → `DynamicPower_TelemetryUpdate(snr)`, a missed telemetry slot →
`DynamicPower_TelemetryUpdate(DYNPOWER_UPDATE_MISSED)`, `DynamicPower_Update(now)` from `loop()`),
per-rate thresholds in `src/src/common.cpp` (`ExpressLRS_AirRateRFperf[]`).

---

## 1. The open issues

| Issue | Reporter's setup | What they see | What they want |
|---|---|---|---|
| **#3776** "Dynamic power not increasing as before" | Gemini, GX12, 2.4 GHz 150 Hz 1:32 (reporter); 100 Hz std, 500 mW max on gliders (commenter) | Sits at 10 mW at 400 m in an open field until the radio gives RSSI alerts. Gliders' min LQ dropped from 92–98 % (before 4.1) to 85–92 % (4.1). The log shows RSSI almost flat while **SNR falls, LQ falls, and power rises too late**. Several pilots went back to fixed power. | Power should rise earlier, as it used to. A min-power setting was suggested, but they say it hides the problem. |
| **#3908** "Sensor lost and slow power increase" | X-band, 4.1 | "Sensor lost" telemetry warnings a few hundred metres out. Power stays very low, then jumps to 1 W, then drops again, all under 1 km. | Smooth, earlier increases, as before 4.1. |
| **#3869** "Total-loss recovery takes up to 4.6 s" | Analysis of the code | When LinkStats stop completely, power climbs one step per 512–769 ms, too slow compared with RX failsafe. Partial loss jumps straight to max, which the reporter calls "backwards". Also: with no RX present while armed, the TX sits at max power for ever. | Faster, deterministic ramp when blind; drop the 512 ms floor; fix the "/500"; ramp down after long silence. |
| **#3893** "Dyn power on telemetry loss causes failsafes at close range" | GX12 internal, 2.4 GHz 250 Hz std, 10 mW-telemetry whoops (EP1, BetaFPV/SpeedyBee Nano, JHEMCU) in bandos, 250 mW max | When the 10 mW downlink drops behind a wall, the TX climbs from 25 mW to the 250 mW max, and the reporter then gets failsafes, cannot reconnect, and power "never comes down" until the RX is power-cycled. Started with 4.x. | On telemetry loss, raise power by **one or two steps** and stop there, not all the way to max. Optionally a setting for how many steps. |

### Where they agree

All four want power to react **earlier, in proportion, and predictably**. #3776 and #3908 (and
the commenters on #3776) describe the same thing: power drifts too low, reacts late, then jumps
to max ("sawtooth"). They date it to 4.1, and that matches the code history exactly (section 3).

### Where they conflict

Only in one case: **the TX hears no telemetry at all ("blind").**

* #3869 and #3908 want power to reach max quickly when blind, because the uplink may be the
  link that failed.
* #3893 wants power to rise only a step or two when blind, because often only the low-power
  downlink failed, and the reporter believes the extra power causes the failsafe.

The TX cannot tell which link failed: all it knows is that nothing came back. No algorithm can
satisfy both in every case; this is the one trade-off to decide (section 5). It is also the
oldest open question in this feature: it was raised in the very first dynamic power PR (#724) and
settled in #844 with the arm switch (section 3).

### Corrections to the reports

* **#3869 overstates the blind ramp time.** It leaves out the disconnect path: after 5 missed
  telemetry slots the TX goes to `disconnected`, and `connectionState == disconnected && isArmed`
  sets config (max) power at once. So today max is reached about 5 telemetry periods after the
  last packet: about **1.3 s** at 250 Hz 1:64 and **1.9 s** at 333 Hz 8ch 1:128, not 3–4.6 s.
  Once the 512 ms gate has expired the "+power (tlm)" bump fires on *every* further missed slot,
  not once per gate. The "/500" (×2) and the 512 ms are deliberate: #1529 describes exactly this
  ("one power bump at 512ms, then one at 768ms, 1024ms…"), and the 512 ms floor protects high
  telemetry ratios (1:2, 1:4), where #1529 testers saw power jump around on short telemetry gaps.
* **#3893's "too much power causes the failsafe" is not supported by the evidence so far.** A bench
  test in the same thread (mha1: a jump from 10 mW to 1 W at 20 cm held the link) contradicts it.
  "Cannot reconnect until the RX is power-cycled" and "power never comes down" are not explained:
  power only comes down on fresh telemetry, so they point to an RX that has stopped sending it, but
  why is still open. (#3835, a 4.1.0 RX lock-up fixed by #3866, does **not** apply: it only affects
  receivers without a BUSY pin, and the reporter's receivers have one.) A log of one such event
  (EdgeTX logging, plus the ELRS Lua state before power-cycling) is needed before designing around it.

---

## 2. The current algorithm (TX, `DynamicPower_Update`)

### 2.1 Inputs

* On every received **LinkStats** packet: the RX's uplink **SNR** (mean over the packets since the
  last LinkStats; for true-diversity RXes a "fuzzy" mix of both radios, see 3.3), uplink **RSSI**
  of the active antenna (last packet), and uplink **LQ** (100-packet window at the RX).
* On every telemetry slot where **no telemetry packet at all** arrived: `MISSED`.
* `connectionState`, `isArmed`, the AUX boost channel, config max power.

SNR only exists for LoRa. The drivers set it to 0 for FLRC (`SX1280.cpp`, `LR2021.cpp`) and GFSK
(`LR1121.cpp`, `LR2021.cpp`), and those rates have `DYNPOWER_SNR_THRESH_NONE` in every table, so they use
the RSSI path. SX127x only runs LoRa.

LinkStats cadence is not fixed: the RX alternates LinkStats with bursts of DATA telemetry, so a
report can arrive every telemetry slot (nothing else to send) or only every few slots.

### 2.2 Order of rules

1. **Overload:** fresh LinkStats with RSSI ≥ −5 dBm → −1 step (also when dynamic power is off).
2. **Dynamic power off:** if overload had lowered power and RSSI is now ≤ −20 dBm, go back to config power. Stop.
3. **Boost / disconnected:** boost switch active, **or** `disconnected && armed` → config (max) power. Stop.
4. **Blind (`MISSED`):** if armed and below max, and more than `max(denom × interval / 500, 512) + 2` ms
   since the last LinkStats → +1 step. Repeats on every further missed slot. Stop.
5. **LQ emergency:** LQ dropped by ≥ 20 against an 8-sample moving average, **or** LQ ≤ 50
   → **straight to config (max) power**. Stop.
6. **Rates without SNR thresholds (FLRC / FSK):** average 5 RSSI reports; below sensitivity + 15 dB → +1 step;
   above sensitivity + 21 dB with LQ average ≥ 95 → −1 step.
7. **Rates with SNR thresholds (LoRa):**
   * keep a 48-sample window of SNR, **only from reports with LQ ≥ 99**;
   * until the window is full, use the per-rate table thresholds;
   * afterwards: down threshold = mean + 0.5 σ; up threshold = mean − k·σ, where k is 3.25 at LQ 100
     and falls linearly to 0.25 at LQ 85, and is forced at least 1 dB below the down threshold;
   * SNR ≥ down threshold and LQ average ≥ 95 → −1 step (every report, no hold-off);
   * SNR ≤ up threshold **and** (RSSI ≤ sensitivity + 21 dB **or** LQ average ≤ 95) → +1 step per 2 dB below the threshold.
8. **LQ fallback:** if nothing above changed power and LQ ≤ 85 → +1 step.

`ResetPower()` (tx_main, on a rate/model/config change) also sets power: to min when not armed, or up to config power when armed and below it.

### 2.3 The "magic" constants

| Constant | Value | Purpose |
|---|---|---|
| `DYNPOWER_LQ_BOOST_THRESH_DIFF` | 20 | LQ drop vs. average that jumps to max |
| `DYNPOWER_LQ_BOOST_THRESH_MIN` | 50 | LQ that jumps to max |
| `DYNPOWER_LQ_MOVING_AVG_K` | 8 | LQ moving average length |
| `DYNPOWER_LQ_THRESH_UP` | 85 | LQ fallback +1 |
| `DYNPOWER_LQ_THRESH_DN` | 95 | LQ average needed to go down |
| hard-coded | 95 | LQ average that allows the SNR path to go up |
| hard-coded | 99 | LQ needed for an SNR sample to enter the statistics |
| `DYNPOWER_RSSI_CNT` | 5 | RSSI average length |
| `DYNPOWER_RSSI_THRESH_UP / _DN` | 15 / 21 dB | RSSI margin above sensitivity; `_DN` also gates SNR increases |
| `StdevAccumulator::WINDOW_SIZE` | 48 | SNR statistics window |
| hard-coded | 13/4, 0.5, 1/4, 15, 1 dB | σ multipliers, LQ slope, minimum separation |
| hard-coded | 2 dB per step | assumed SNR gain per power step |
| hard-coded | −5 / −20 dBm | overload / recover |
| hard-coded | 512 ms, ×2 | blind-bump gate |
| per rate | `DynpowerSnrThreshUp/Dn` | initial SNR thresholds (only until the window fills); **also** the RX/TX diversity "fuzzy SNR" threshold |

### 2.4 Why it is hard to predict

* **The SNR thresholds are relative to the link's own recent past, not to what the link needs.**
  The down threshold is "0.5 σ above the recent mean". About 30 % of reports clear that bar on any
  steady link, so power steps down. The mean then follows (the window is 48 reports, 10–30 s),
  and the next steps follow. Nothing ties this to an absolute margin, so power **ratchets down
  until LQ starts to fall** (only LQ-99 samples enter the window) or RSSI nears sensitivity + 21 dB.
  That is the "sits at 10 mW at 400 m" of #3776 and the "keeps very low power" of #3908.
* **Increases on SNR are blocked while RSSI looks fine.** The `isSignalBad` gate needs RSSI ≤
  sensitivity + 21 dB or LQ average ≤ 95. With interference, multipath or a dual-band link, SNR drops
  while RSSI stays high, so only the slow LQ average can unlock an increase. That is exactly the
  #3776 glider log: flat RSSI, falling SNR and LQ, power late.
* **When it finally reacts it jumps to max.** LQ falling 20 points from its average (e.g. 99 → 79)
  goes straight to config max, then the ratchet walks down again: the #3908 sawtooth.
* **Hysteresis can be smaller than one power step.** Up is only forced ≥ 1 dB below down; a power
  step is 3–4 dB. A step down can land below the up threshold.
* **Gemini / X-band** (#3776 and #3908 both use them) probably make it worse: SNR reports from two
  radios/bands widen σ, which pushes the up threshold further down (mean − 3.25 σ) while the
  down threshold stays near the mean. The LR1121 X-band rows also reuse 2.4 GHz values, and the
  table itself says "These SNR_SCALE values all need to be checked!".
* **Timing depends on hidden quantities**: LinkStats cadence depends on rate, TLM ratio and
  whether data telemetry is queued; the blind gate uses ×2 and a 512 ms floor; down steps have no
  hold-off at all; the LQ average updates per report, so its time constant changes with rate.
* **Three different "up" behaviours**: +1 per 2 dB (SNR), +1 (LQ ≤ 85 or RSSI), and straight to max
  (LQ emergency or disconnect), chosen by thresholds a pilot cannot see.

---

## 3. What the history tells us

Closed issues and merged PRs read for this: PRs #724, #844, #894, #1113, #1286, #1360, #1529,
#1734, #2143, #2242, #3302, #3577, #3639, #3865 (open); issues #305, #1111, #1233, #1309, #1691,
#2109, #2397, #2852, #3174, #3283, #3708, #3735, #3835.

### 3.1 Timeline

| When | Change | Why | What went wrong next |
|---|---|---|---|
| 2021, 1.x (#724) | First dynamic power: RSSI vs sensitivity (−15 / −30 dB), LQ drop of 20 or LQ < 50 → max | Save power, heat, RF noise. Max power = the user's ceiling, like Crossfire. | Telemetry asymmetry raised immediately (RX outranged by TX, "power stuck low when telemetry is lost"); deferred. |
| 2021 (#844) | **Armed + disconnected → max** | Need a reaction to lost telemetry, but not "max whenever telemetry is missing": that would blast max between packs and with no RX at all. The arm switch says "a model should be there". | Maintainers summed it up in one table (below) and liked it for being predictable. |
| 2021 (#894) | RSSI thresholds 15 / 21 dB | **21 = 15 + 6 dB: two 3–4 dB power steps, so one step down can never cross the up threshold.** | – |
| 2021 (#1113, #1309) | Start at min power, not max | Expected behaviour on the bench; arm switch covers the far-away restart. Power **must not** drop on disarm or disconnect (accidental disarm in flight). | – |
| 2022 (#1286, #1360) | LQ-adjusted RSSI thresholds, LQ averages | Bando LQ dips (#1233) | Reviewer: "a pile of rules piled on top of other rules"; LQ average started at 0 and caused spurious bumps (#1360). |
| 2022, 3.0 (#1529) | **SNR-based**, RX averages SNR per LinkStats, multi-step up, blind ramp from 512 ms, per-rate SNR table; RSSI kept for FLRC | RSSI is unreliable with LNA receivers; SNR predicts loss better; react 5× faster (#1233) | Testers saw erratic power at 1:4/1:8 telemetry (blind bumps on short gaps). The table was set from bench data; "down thresholds were not tested in real flights". |
| 2022 (#1734) | Disconnect needs ≥ 512 ms | At 1:2 and high rates, the TX flipped in and out of `disconnected` (and to max) many times a second. | – |
| 2023 (#2143) | True-diversity RX reports both radios; "fuzzy SNR" mixes them, **using the dynpower table's DN−UP as its threshold** | #2109: power followed the worse radio | Coupling: the dynpower table now also tunes RX diversity. |
| 2025, 3.5 (#3174, #3283) | – | **Fixed SNR thresholds fail on LR1121 receivers and at 500 Hz**: their SNR tops out at 8–9 dB, below the 9.5 dB down threshold, so power never comes back down. | Led to #3302. |
| 2026, 4.0 (#3302) | **Adaptive thresholds**: mean − 3.25σ / mean + 1.5σ over LQ-99 samples, `isSignalBad` gate | Make LR1121 receivers work without new table values. | Reviewer: "uses more power… gets stuck on higher power", the `isSignalBad` gate was added to rein that in. |
| 2026, **4.1** (#3577) | Down threshold mean + 1.5σ → **mean + 0.5σ** | Too much power in 4.0 | **#3776 and #3908**: drifts too low, reacts late, sawtooths. First released in 4.1.0. |

The armed/disarmed table from #844, still the clearest statement of the design:

|              | Telemetry received   | No telemetry             |
|--------------|----------------------|--------------------------|
| **Armed**    | RSSI/SNR/LQ adjustments | Max configured power  |
| **Disarmed** | RSSI/SNR/LQ adjustments | Keep power at current level |

### 3.2 Lessons for a new design

1. **The pendulum.** Fixed SNR thresholds broke where the receiver's SNR cannot reach the down
   threshold (#3174, #3283). Relative thresholds fixed that but have one knob that trades "stuck
   high" (4.0) against "drifts low" (4.1), and no setting of it ties power to the margin the link
   actually needs. A fix must keep **absolute** thresholds and also handle **SNR saturation**,
   which differs between the four radio chips (section 4.1).
2. **Up/down gap ≥ one power step** (#894). This is what stops oscillation; 4.x lost it.
3. **Timing must not depend on how often reports arrive.** At 1:2 or with no data telemetry,
   reports can arrive every few ms; with telemetry bursts, every few hundred ms. Counting reports or
   slots makes behaviour change with TLM ratio (#1529, #1734).
4. **Keep the arm-switch contract** (#844, #1113, #1309): armed and blind → max; never drop power on
   disarm or disconnect. Pilots and the docs rely on it, and it is why "no RX while armed → max"
   (#3869) is intended, not a bug.
5. **Fewer, non-overlapping rules** (#1286 review). Averages over averages make the time constants
   depend on rate and TLM ratio, and have initialisation traps (#1360).
6. **The SNR table is shared** with the diversity "fuzzy SNR" (`Radio.FuzzySNRThreshold`, set in
   both `rx_main.cpp` and `tx_main.cpp`). Retuning dynpower must not silently retune diversity.
   (Aside: the TX computes it as UP − DN, which is negative, while the RX uses DN − UP. On the TX
   this makes `fuzzy_snr()` always average; it affects only the downlink SNR the TX reports, not dynpower,
   but is worth a separate look.)
7. **Many "dynamic power" reports are not dynamic power**: wrong arm polarity (#1111), baud rate
   (#2575), RX lock-up on BUSY-less receivers (#3835), LR1121 RSSI calibration (#3708). Logs settle these quickly.

---

## 4. Proposal: fixed margin band, fast up, slow down, on a fixed clock

One idea: **keep the uplink inside a fixed margin band.** Go up as soon as the margin is too
small, by as many steps as needed. Go down one step only after a fixed time with plenty of
margin. Each rule can be explained to a pilot in one sentence, and all timing is in milliseconds,
not in reports.

### 4.1 What the radios report (from the Semtech documents)

Sources: SX1276/77/78/79 datasheet rev 4, SX1280/81 datasheet v3.2, LR1121 user manual v2.1,
LR20xx datasheet v2.1, AN1200.102 (LR2021 LoRa performance).

**SNR.** All four chips report LoRa packet SNR the same way: an estimate for the last packet,
two's complement, ×4 (so 0.25 dB steps). SNR is the signal power relative to the noise in the
channel bandwidth. **0 dB means the signal is as strong as the noise; above 0 the signal is above the
noise floor.** LoRa can decode below 0, down to its demodulator limit:

| SF | 5 | 6 | 7 | 8 | 9 |
|---|---|---|---|---|---|
| Demodulator SNR limit (SX127x table 13; SF5 from the 2.2 dB SF5→6 step in AN1200.102) | ≈ −2.8 dB | −5 dB | −7.5 dB | −10 dB | −12.5 dB |

Notes from the documents:

* **SX1280:** "Actual SNR in dB = SnrPkt/4, noting that **only negative values should be used**"
  (datasheet p. 134; revision history: "SNR usage clarified"). SNR is only available for LoRa and ranging,
  not for FLRC/GFSK/BLE (p. 93). This fits #3283: positive readings saturate (about 8–9 dB at 500 Hz).
* **LR1121:** "The SNR value is an unbiased scaled value" (UM p. 70). No limit on the positive range is stated.
* **LR2021:** same format; no limit on the positive range stated (datasheet p. 156).
* **SX127x:** register 0x19, same format; the datasheet uses SNR < 0 vs ≥ 0 to choose the RSSI formula (p. 87).
* **FLRC and GFSK give no SNR on any chip.** The drivers set 0 (`SX1280.cpp`, `LR1121.cpp`, `LR2021.cpp`).

So SNR is accurate where it matters most, **around and below 0 dB**, and the same on every chip
there. It is unreliable or saturated well above 0, at a level that differs per chip and rate.

**RSSI.** All four drivers already report the *signal's* own power, valid even below the noise floor:

* SX127x and SX1280 report RSSI over the whole packet (signal + noise). Semtech says to add the SNR when it is negative
  (SX127x p. 87: `-157 + PacketRssi + PacketSnr*0.25` when SNR < 0; SX1280 p. 93: "If the SNR ≤ 0, RSSI_real
  = RSSI_measured – SNR"). Both ELRS drivers do this (`negOffset`).
* LR1121 and LR2021 also report a *signal* RSSI, "estimation of RSSI of the LoRa signal (after despreading)"
  (LR1121 UM p. 70, LR20xx p. 156). For LoRa, the ELRS drivers appear to read this field (`buf[5]` / `buf[6]`),
  although their comments say "RssiPkt"; worth confirming.
* Caveats: SX127x packet RSSI linearity "is not guaranteed" above −100 dBm, and its constants "may vary with
  the front-end setup" (p. 87). LR1121 RSSI needs per-board calibration (#3708).

**Margin, in one number.** Sensitivity is "−174 dBm/Hz + NF + 10log10(BW) + SNR limit" (AN1200.102 p. 8),
so on a link limited only by thermal noise:

  **RSSI − sensitivity = SNR − SNR limit** = how many dB the signal is above where decoding stops.

* RSSI − sensitivity works for **every chip and every modulation** (FLRC/GFSK included), and does not saturate.
  It is what the FLRC path already uses.
* It misses one thing: **interference.** Noise above the thermal floor lowers SNR but not the signal's RSSI.
  Only SNR sees that.
* At the up threshold used below (RSSI 15 dB above sensitivity), a link limited only by thermal noise has SNR ≈ 15 + limit = +12 (SF5)
  to +2.5 dB (SF9), always above 0. So **SNR below 0 while RSSI says there is margin means interference**
  (or an RSSI reading that is wrong). That is exactly the #3776 glider log: flat RSSI, falling SNR.

The TX also does not know the RX's chip (no field or spare bits in `OTA_LinkStats_s`), and the RX can be a
different chip from the TX. A design that needs per-chip SNR maxima cannot work from the TX's table.
This one doesn't need them.

### 4.2 Inputs, collected per tick

The TX evaluates once per **tick** = max(250 ms, one telemetry period). That is 250–384 ms on every
current rate and ratio, so the behaviour no longer depends on the TLM ratio or on telemetry bursts
(lesson 3). During a tick it keeps:

* **margin**: the lowest (RSSI − sensitivity) of the LinkStats received in the tick, using the rate's
  `RXsensitivity`. All modulations.
* **SNR** (LoRa only): the lowest SNR of the LinkStats received in the tick.
* **LQ**: the lowest uplink LQ received in the tick.
* **heard**: whether any telemetry packet (LinkStats or DATA) arrived in the tick.

Using the worst report errs on the safe side and needs no averaging.

Thresholds (lesson 2: the down/up gap is wider than one 3–4 dB power step):

| | Margin (RSSI − sensitivity), all modulations | SNR, LoRa SF7 and up | SNR, LoRa SF6 | SNR, LoRa SF5 |
|---|---|---|---|---|
| **Up** if | < 15 dB (as FLRC today) | < 0 dB: signal not above the noise floor | < 0 dB | < +2 dB |
| **Down** only if | ≥ 21 dB (#894) | ≥ +4 dB: one power step above 0 | ≥ +3 dB | ≥ +6 dB |

The SNR thresholds depend only on the spreading factor, not on the chip. In the rules below, **SNR up** and
**SNR down** mean the two values for the current rate:

* **SF7 and up: 0 and +4 dB.** These stay in or close to the region where Semtech says SNR is valid.
* **SF6: 0 and +3 dB.** The SX127x tops out at 4–5 dB on SF6 and sometimes reports 3 dB on 200 Hz, so +4 could leave power stuck
  high. SF6 is used by 2.4 GHz 250 Hz, and 900 MHz 200 Hz, 100 Hz 8ch and D50.
* **SF5: +2 and +6 dB.** SF5 stops decoding at about −3 dB, so a threshold of 0 leaves too little warning. On the
  LR1121 it came only about 3 dB before 10 % loss, against 6 to 13 dB on SF6 to SF9. SF5 is used by 2.4 GHz 500 Hz
  and 333 Hz 8ch, and 900 MHz 250 Hz and 200 Hz 8ch.
* **+6 dB is close to the SF5 ceiling,** so it can't go higher: on the 2.4 GHz SF5 rates the LR1121 topped out at about 7 dB
  and the SX1280 at 8–9 dB. See section 5.

The per-rate `DynpowerSnrThreshUp/Dn` columns are no longer needed (the diversity "fuzzy SNR" gets its own constant, lesson 6).

### 4.3 Rules, once per tick (first match wins)

| # | Condition | Action |
|---|---|---|
| 1 | Boost switch on | Max power (unchanged) |
| 2 | RSSI ≥ −5 dBm in the tick, and on LoRa SNR ≥ 0 | −1 step (overload; the SNR check is new, see section 5) |
| 3 | Not heard, and also not heard in the previous tick, while armed | +1 step; restart the down timer |
| 4 | TX declares `disconnected` while armed (existing logic, ≥ 512 ms) | Max power (unchanged) |
| 5 | LQ < 50 | Max power |
| 6 | margin < 15 dB, or SNR < SNR up (LoRa), or LQ < 95 | +N steps at once, N = the largest of: ⌈(15 − margin) / 3⌉; ⌈(SNR up − SNR) / 3⌉ (LoRa); 1 if LQ < 95; 2 if LQ < 80. Reset the down timer. |
| 7 | margin ≥ 21 dB, SNR ≥ SNR down (LoRa), and LQ ≥ 95 | If every LinkStats has met this for **1 s** → −1 step, restart the timer |
| 8 | LinkStats inside the band | Hold; restart the down timer |
| 9 | No LinkStats this tick | Hold; leave the down timer running |

**Rule 9 matters.** With data telemetry queued, LinkStats arrive only about every 512 ms, so many ticks have none. If those
restarted the timer, it would never reach 1 s and power would stay high. Power still only goes down on a tick that has LinkStats.

Not armed, no telemetry: hold power (unchanged, lesson 4).

What goes away: the SNR statistics window and σ multipliers, the LQ moving average and the
"drop of 20" jump, the 5-report RSSI average, the `isSignalBad` gate, the ×2/512 ms blind gate,
the LQ ≥ 99 sample filter, the separate RSSI and SNR code paths, and the per-rate SNR threshold columns.
The constants that remain: margin 15 / 21 dB, SNR 0 / 4 dB (SF6: 0 / 3 dB, SF5: 2 / 6 dB), 3 dB per step, LQ 95 / 80 / 50,
250 ms tick, 1 s down hold.

### 4.4 What a pilot can rely on

* **One rule for every chip and modulation:** "keep the signal 15–21 dB above the receiver's
  sensitivity, and on LoRa keep it above the noise floor."
* **Up:** within one tick (≤ 384 ms) of a LinkStats showing low margin, a signal too close to
  the noise floor, or low LQ, by as many steps as the shortfall needs. Max only for LQ < 50, the boost switch,
  or a lost link while armed.
* **Down:** one step per second at most, and only while every report shows full margin, SNR of at
  least +4 dB (+3 dB on SF6, +6 dB on SF5), and LQ ≥ 95. 1 W → 10 mW takes about 6 s.
* **No oscillation:** the 6 dB margin gap is wider than a step, the SNR gap is about one step (3 dB on SF6, 4 dB elsewhere),
  and any increase restarts the down timer.
* **Blind:** +1 step per tick from the second silent tick (about 0.5 s), then max at disconnect.
  At 250 Hz 1:64: +1 at ~0.5 s, +1 at ~0.75 s, +1 at ~1.0 s, max at ~1.3 s. Same total time as
  today, but no dependence on the LinkStats cadence. Telemetry gaps under one tick are ignored,
  which avoids the jumpy power at high TLM ratios seen in #1529.
* **After loss:** as soon as telemetry is back, rules 5–9 apply, so power comes down by itself.

### 4.5 How each issue fares

| Issue | Under the proposal |
|---|---|
| **#3776** | Absolute thresholds mean power cannot ratchet below 15 dB of margin, so it will not sit at 10 mW at 400 m when the link is thin. The "flat RSSI, falling SNR" glider case is the SNR up rule: it steps up within one tick, with no RSSI gate. |
| **#3908** | No ratchet down to the edge and no jump to max on a moderate LQ dip, so no sawtooth. Telemetry warnings ("sensor lost") should also improve: if the RX is set to "Match TX" power (#2242), its downlink drops with the TX's, so keeping a real margin helps both directions. |
| **#3869** | The blind ramp is time-based (+1 per tick from ~0.5 s), and max is reached at disconnect, about 1.3–1.9 s. **"Max with no RX while armed" is kept on purpose** (#844): a crashed or lost model is exactly when you want max power to re-link (e.g. to get its GPS position). Disarming does not lower power either (#1309). |
| **#3893** | **Partly met.** Moderate LQ dips now give +1 or +2 steps instead of max, and power comes down automatically once telemetry returns. **Not met:** on complete telemetry loss while armed, power still reaches max at disconnect. The cause of their unrecoverable failsafes is still unknown, and the evidence so far does not point at the power level; ask for a log of one. Pilots who never want more than X can set max power to X. |
| #3174 / #3283 (closed, but the reason for 4.0's change) | Going down needs SNR ≥ +4 dB (+3 dB on SF6, +6 dB on SF5), not 9.5 dB. That is below the observed saturation on SX1280 at 500 Hz (8–9 dB) and on LR1121 (about 7 dB on 2.4 GHz SF5, 8 dB or more elsewhere). RSSI margin does the real work. No statistics, no per-chip tables. |

### 4.6 Why not just tune today's rules?

Simulated on the 19 clean LoRa sweeps (LR1121 and SX127x), LinkStats every 0.5 s, 5 random seeds. Each cell is % of packets lost @
mean power in dBm. "Margin floor" is today's rules plus one condition: only step down at 21 dB of RSSI margin or more.

| | Steady path, 5 dB fading | 15 dB interference bursts | Flight out and back | Sudden 15 dB drops |
|---|---|---|---|---|
| Always 1 W | 0.55 @ 30.0 | 0.13 @ 30.0 | 0.02 @ 30.0 | 0.09 @ 30.0 |
| Today | 2.77 @ 25.7 | 1.30 @ 23.6 | 0.68 @ 20.9 | 1.53 @ 23.9 |
| Today + margin floor | 0.69 @ 28.0 | 0.41 @ 25.5 | 0.18 @ 24.8 | 0.25 @ 27.9 |
| Today, best tuning found | 0.69 @ 27.8 | 0.52 @ 26.2 | 0.02 @ 25.5 | 0.88 @ 26.1 |
| **This proposal** | 0.56 @ 29.7 | 0.13 @ 27.0 | 0.03 @ 27.0 | 0.10 @ 28.7 |

* **Tuning doesn't remove the ratchet** described in 2.4. With only 0.5 dB of fading, today's rules still lose 1.4 % of packets. The
  proposal loses none.
* **Tuned rules still depend on the LinkStats cadence.** From 0.06 to 1 s apart, their loss goes from 0.24 to 1.17 %. The proposal's
  goes from 0.25 to 0.31 %.
* **The margin floor is a reasonable stopgap** for a current release, but it is weaker on receivers whose RSSI reads high: with RSSI
  12 dB higher, its loss goes from 0.43 to 1.65 %, against 0.25 to 0.47 % for the proposal.
* Fading, interference and power steps are assumed, and telemetry always arrives, so rules 3 and 4 are not tested. Compare the
  rows with each other, and don't read them as flight results. The SX1280 and FLRC are not included, because that run leaked.

---

## 5. The trade-off to decide

**Blind behaviour.** Recommendation: **keep "climb, then max at disconnect"** (rules 3–4). It is the
#844 contract that pilots and the docs rely on. When blind, the uplink may be the link that
failed, and a second or two of extra power costs far less than a failsafe that more power would
have prevented. Nothing so far shows that the #3893 failures are caused by too much power.

If the #3893 behaviour is wanted anyway, the simplest version is one option, "max steps when blind"
(default: unlimited), which caps rules 3–4 at last-good-power + N steps. We recommend **not** adding
it now: it is a setting most pilots cannot judge, and since #1113 the project has avoided new options
when Max Power or the boost switch already cover the need.

**Other choices made for simplicity**

* **Margin first, SNR as the interference check.** SNR alone cannot measure margin above about 0 dB
  on SX1280 (Semtech: use only negative values), and its maximum differs per chip. RSSI alone misses
  interference. Using each where it is valid gives one rule set for all chips and modulations.
* **The SNR needed to go down** (+4 dB, +3 dB on SF6, +6 dB on SF5) is only a coarse "clearly above the noise" check, and it must
  stay below every chip's saturation, or power sticks high as in #3174. The LR1121 passes: its best SNR was about 7 dB
  on the 2.4 GHz SF5 rates and 8 to 15 dB elsewhere. That leaves only about 1 dB to spare on those two. The SX1280 passes too, with
  8–9 dB on SF5 and 11 dB or more elsewhere. The SX127x doesn't do SF5, but tops
  out at only 4–5 dB on SF6 and 6–8 dB on SF7 to SF9, which is why SF6 goes down at +3 dB. Check the LR2021 too (section 6). If one tops out less than about 1 dB above its threshold, use "SNR at the highest value this receiver has
  reported" as the fallback.
* **More average power is the price:** about 3–6 dB more than today in the simulation (section 4.6), with most path losses near
  the 10 mW range limit or beyond.
* **Keep the RSSI margin on LoRa.** Using only SNR and LQ, with SNR thresholds set per spreading factor, saves about 2–4 dB of that. But SNR gives less
  warning, so sudden 15 dB drops cost 1.3 % of packets instead of 0.1 %. A 9/15 dB margin with the same SNR thresholds is in between: about 1–1.5 dB less power,
  and 0.4 % lost on drops. We recommend against that too: the SX1280 receiver's RSSI read about 12 dB higher than the LR1121's for
  the same input, so its margin rule already reacts about 11 dB later. Keep 15/21 dB for all modulations.
* **FSK has no interference check.** K1000 and the DK rates report no SNR, so only LQ reacts to interference. These
  rules don't improve that.
* **2.4 GHz FSK has little real margin.** The LR1121 is protected only because its RSSI reads about 11 dB low there. With RSSI 12 dB
  higher, simulated loss rises from about 0.5 % to 1.1–1.3 %, under today's rules or these, against 0.25 % at 1 W. Correct the
  K1000 and DK sensitivity in the table (section 6), or give FSK a larger margin.
* **Sensitivity comes from the TX's table**, but the RX may be a different chip. Semtech's own
  comparison puts LR11xx/LR20xx about 3–3.5 dB more sensitive than SX127x (AN1200.102). An error of that size
  only shifts the 15–21 dB band; it does not break it.
* **SX127x RSSI wraps to 0 at the range limit, and today's overload rule then lowers power.** Seen on the BR1 at 25 Hz, starting
  about 4 dB before 10 % loss. It is a bug in the current firmware, with dynamic power on or off
  ([details](dynamic-power-bench/analysis-sx127x-br1.md#the-rssi-wrap)). Fix the receiver driver on its own, ahead of this
  proposal. Rule 2's SNR check protects links to receivers that still have the old firmware.
* **RSSI accuracy matters more now.** It already does for FLRC/GFSK. The two 2.4 GHz receivers tested differ by about 12 dB, which is
  most of the 15 dB margin, so the real margin a pilot gets depends on the receiver.
  The BR1 reads low, so it reacts early and uses more power than it needs. SX127x RSSI is non-linear above
  −100 dBm (only relevant to going down, which then happens a little early or late), and LR1121 needs
  RSSI calibration (#3708). The SNR up rule catches the dangerous case: RSSI reading too high while the
  link is actually poor.
* Proportional up-steps use 3 dB per step. Real steps are 3–4 dB, so this can overshoot by one
  step, which is the safe direction.
* No averaging on the TX: the RX already averages SNR per report, the tick takes the worst report,
  and the 1 s down hold filters noise where it matters (going down).
* Min-power floor (#3865) fits as-is: it replaces `MinPower` as the bottom.

## 6. Suggested next steps

0. Fix the SX127x RSSI wrap (section 5). It is small and does not depend on the rest. Written on `fix/sx127x-rssi-wrap`, not yet
   tested on hardware. If a stopgap is wanted before the new rules, add the margin floor from section 4.6.
1. Ask the #3893 reporter for a log of one failsafe that needs an RX power cycle (EdgeTX log, plus the ELRS Lua state before power-cycling).
2. Bench-check with one receiver of each chip (SX127x, SX128x, LR1121, LR2021) at a few rates:
   * Margin (RSSI − sensitivity) and SNR at the point where LQ starts to drop. This confirms the
     `RXsensitivity` values and that margin ≈ SNR − limit when there is no interference.
   * The highest SNR each chip reports at close range, to confirm the +4 dB down check (+3 dB on SF6, +6 dB on SF5) is always
     reachable.
   * RSSI against a known signal level (LR1121 calibration, SX127x non-linearity).
   * 2.4 GHz FSK sensitivity. The LR1121 reached 10 % loss at K1000 at a calculated −91 dBm, against −103 dBm in the
     table. The margin still worked because its RSSI read about 11 dB low there. A receiver that reads correctly
     could get only a few dB of warning. Check on a second receiver before changing the table.
   * FLRC warning. The SX1280 got only 4–7 dB between margin < 15 and 10 % loss, in a run with a signal leak that
     probably made it look worse. FLRC has no SNR rule, so if a clean run confirms this, it needs a larger margin.
   * SX1280 loss points on LoRa, from a repeat with better shielding.
   * That the LR1121/LR2021 drivers read the despread signal RSSI for LoRa (`buf[5]` / `buf[6]`), and fix the comments.
   * That FLRC and GFSK send SNR 0 over the air. Confirmed for LR1121 GFSK and SX1280 FLRC; the new rules ignore SNR on those rates.
3. Give the diversity fuzzy-SNR its own constant, since the SNR threshold columns go away (and check the TX's UP − DN sign).
4. Implement the per-tick rules in `dynpower.cpp` (it gets smaller), and remove `StdevAccumulator`/`MovingAvg` from it.
5. Add native unit tests that feed report sequences (steady, slow fade, interference with flat RSSI and falling SNR,
   blind for N ticks, recovery, SNR saturating at +7 dB on SF5, FLRC/GFSK with SNR 0, RSSI over-reading with poor SNR,
   1:2 telemetry with reports every few ms, LinkStats only every 512 ms on a strong link, which must still reach minimum
   power) and assert the power sequence.
6. Flight-test against the #3776 glider log and a bando run like #3893.
