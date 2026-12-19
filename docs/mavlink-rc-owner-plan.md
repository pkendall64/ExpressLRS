# MAVLink RC owner: Handset / GCS / None

## Context
This supersedes ExpressLRS/ExpressLRS#3666. Instead of an RX toggle, the TX chooses who owns the RC channels in MAVLink mode:
- **Handset:** today's behaviour.
- **GCS:** Mission Planner's joystick `RC_CHANNELS_OVERRIDE`.
- **None:** telemetry modem only.

The RX also stops sending MAVLink RC when a secondary serial port already carries RC.

## Changes to existing firmware

### Link mode: [common.h](include/common.h), [config.h](lib/CONFIG/config.h), [TXModuleParameters.cpp](lib/tx-crsf/TXModuleParameters.cpp)
- **Today:** `linkMode` (2 bits) is Normal or MAVLink.
  - **Change:** add `TX_MAVLINK_GCS_RC_MODE = 2` and `TX_MAVLINK_NO_RC_MODE = 3`. No config migration is needed, and existing MAVLink models stay on the Handset owner.
- **Today:** about 19 `== TX_MAVLINK_MODE` checks.
  - **Change:** replace them with a `TxConfig::IsMavlinkMode()` helper, in tx_main, TXModuleParameters, config.cpp:572, menu, devBackpack and TXUSBConnector.
- **Today:** Lua shows `"Normal;MAVLink"`.
  - **Change:** `"Normal;MAVLink;MAVLink GCS RC;MAVLink No RC"`. It can still only change while disconnected.
- **Today:** the sync packet sends `otaProtocol = GetLinkMode()` ([tx_main.cpp:422](src/tx_main.cpp:422)).
  - **Change:** send `TX_MAVLINK_MODE` for any MAVLink variant. The RX and older RXs are unaffected.

### USB auto-switch: [tx_main.cpp:1150](src/tx_main.cpp:1150)
- **Today:** with no handset (`noCrossfire`), MAVLink on USB sets `TX_MAVLINK_MODE`.
  - **Change:** set `TX_MAVLINK_GCS_RC_MODE` instead. If the link mode is already a MAVLink variant, leave it alone.

### Uplink MAVLink filter: new in [MAVLink.cpp](lib/MAVLink/MAVLink.cpp), called from `HandleUARTin`
- **Today:** USB and backpack MAVLink bytes are pushed raw into `uartInputBuffer`.
  - **Change:** frame them on `MAVLINK_COMM_1` (`MAVLINK_COMM_NUM_BUFFERS` becomes 2) and re-serialise each message into `uartInputBuffer`. The pattern is the same as `SerialMavlink::sendQueuedData`.
- `RC_CHANNELS_OVERRIDE`:
  - **GCS RC:** taken out of the stream and applied as channels.
  - **Handset:** dropped.
  - **No RC:** passed through.
- `MAV_CMD_COMPONENT_ARM_DISARM`: passed through, and sets `gcsArmCmd` from param1.
- `MANUAL_CONTROL` and everything else: passed through untouched.
- **New `US_to_CRSF`** in [crsf_protocol.h](include/crsf_protocol.h).
  - Channels 1–16 are used. Ignore/release values keep the previous value, and channels start at centre.

### Channel data and RC packets: [handset.h](lib/Handset/handset.h), [tx_main.cpp](src/tx_main.cpp)
- **Today:** `Handset::RCDataReceived` always copies into `ChannelData`.
  - **Change:** skip the copy in GCS RC and No RC modes. `RCdataLastRecv` and the callback are kept.
- **New:** in GCS RC mode, an override:
  - writes `ChannelData`;
  - runs `PerformChannelOverrides`;
  - stamps `gcsRcLastRecv`.
- **Today:** `SendRCdataToRF` ([tx_main.cpp:526](src/tx_main.cpp:526)) stops channels when the handset has been quiet for more than 1 s. It still sends them if the handset has never been heard from.
  - **Handset:** as today, but in MAVLink mode a handset that has never been heard from counts as stale.
  - **GCS RC:** the same staleness rule, using `gcsRcLastRecv` in place of the handset time: never received, or more than 1 s old, means `dontSendChannelData`. The RC/DATA packet scheduling is unchanged from 4.1.
  - **No RC:** always `dontSendChannelData`.

### Arm state: [TXModuleEndpoint.cpp:150](lib/tx-crsf/TXModuleEndpoint.cpp:150), [PPMHandset.cpp](lib/Handset/PPMHandset.cpp), tx_main
- **Today:** `isArmed` comes from the handset: the status-byte switch, or ch5. It is both the OTA arm bit (ch5 on the RX) and the TX's guard state.
  - **Change:** the handset's arm state is recorded in `handsetArmed` in every mode.
  - **Change:** `isArmed`, the OTA bit, is `handsetArmed` in Handset mode and ch5 of the override in GCS RC mode. It's unused in No RC mode.
- **New:** `txIsArmed() = isArmed || handsetArmed || gcsArmCmd`.
  - `gcsArmCmd` is cleared on link mode change.
  - `EVENT_ARM_FLAG_CHANGED` fires when `txIsArmed()` changes.
- **Today:** the TX guards use `isArmed`.
  - **Change:** these switch to `txIsArmed()`:
    - dynamic power hold (tx_main.cpp:762)
    - RX WiFi send (tx_main.cpp:995)
    - the Lua ISARMED flag
    - devButton, devScreen, menu, devVTX, devGsensor
    - the devBackpack DVR trigger
  - `TLM_RATIO_DISARMED` (tx_main.cpp:371, :557) stays on `isArmed`, to match the RX.

### RX: [SerialMavlink.cpp](src/rx-serial/SerialMavlink.cpp)
- **Today:** `sendRCFrame` always sends `RC_CHANNELS_OVERRIDE`.
  - **Change:** skip it when Serial2 or Serial3 is CRSF, inverted CRSF, SBUS, inverted SBUS or SUMD.
    - ESP32 only.
    - Checked at construction or `event()`.
    - DJI RS Pro doesn't count, because it's a gimbal output.

## Verification
- **New `test/test_mavlink`** (`pio test -e native -f test_mavlink`) checks that:
  - messages pass through byte-exact, including ones split across calls, and including `MANUAL_CONTROL` and `ARM_DISARM`;
  - the override is taken in GCS RC mode, dropped in Handset mode and passed in No RC mode;
  - ignore/release values hold the previous value;
  - µs↔CRSF round-trips;
  - the arm command is detected.
- Run `pio test -e native`, then build ESP32 and ESP8285 TX and RX targets.
- **Bench** (Mission Planner over USB, plus an ESP32 RX):
  - **GCS RC:** the joystick drives the RX outputs at a hybrid rate (e.g. 50 Hz) and at 100 Hz Full. When the joystick stops, overrides stop after about 1 s while the link stays up.
  - **No RC:** the link stays up, there's no override from the RX, and parameter download is faster.
  - **Auto-switch:** a TX with no handset switches to GCS RC.
  - **Arming:** the Mission Planner Arm/Disarm buttons, the handset arm switch, and GCS ch5 each set ISARMED. The Arm button doesn't change the RX's ch5.
  - **Handset with Serial2 SBUS:** no MAVLink RC on the primary port, and SBUS still carries RC.
