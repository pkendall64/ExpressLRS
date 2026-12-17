#pragma once

/**
 * What the receiver's I/O pins can do: which modes an output may use, which pins each serial port has,
 * and which protocols those pins can run. Used to start the ports, and by Lua and the web UI to offer
 * only what the pins can do.
 */

#include "targets.h"

#if defined(TARGET_RX)
#include "config.h"

/**
 * What an output's pin can be used for besides the servo modes. Sent to the web UI as each output's
 * "features", so the values must not change.
 */
enum eOutputFeature : uint16_t
{
    OUTPUT_FEATURE_SERIAL_TX = 1 << 0,  // primary Serial TX (the UART0 TX pin)
    OUTPUT_FEATURE_SERIAL_RX = 1 << 1,  // primary Serial RX (the UART0 RX pin)
    OUTPUT_FEATURE_I2C_SCL = 1 << 2,
    OUTPUT_FEATURE_I2C_SDA = 1 << 3,
    OUTPUT_FEATURE_DSHOT = 1 << 4,      // DShot and DShot 3D
    OUTPUT_FEATURE_SERIAL2_RX = 1 << 5,
    OUTPUT_FEATURE_SERIAL2_TX = 1 << 6,
    OUTPUT_FEATURE_SERIAL3_RX = 1 << 7,
    OUTPUT_FEATURE_SERIAL3_TX = 1 << 8,
};

/**
 * @brief What output ch can be used for (eOutputFeature flags). Each function is offered on the target's
 * own pin for it if it has one, else on any output the primary Serial doesn't always use. Output-only
 * pins only get the functions that don't need an input. Modes that can only be on one output at a time
 * (I2C, Serial2/3 RX and TX) are left to the caller to check.
 */
uint16_t getOutputFeatures(uint8_t ch);

/**
 * @brief True if output ch may use this mode: the servo modes, or a mode its features allow
 */
bool isOutputModeAllowed(uint8_t ch, uint8_t mode);

/**
 * @brief Put outputs whose mode their pin can't use back to 50Hz (e.g. the defaults' Serial RX or I2C, or
 * modes set before the pins were made output-only), so the outputs, serial ports, Lua and the web UI all
 * see the same mode. Call after loading the config.
 */
void resetDisallowedOutputModes();

/**
 * @brief Pins for the primary Serial, always the UART0 pins: each is the target's own Serial pin, unless
 * that is an output set to another mode, else the UART0 pin if it is an output set to Serial. Either can be
 * UNDEF_PIN, so a protocol that only needs one direction leaves the other pin free as an output. Debug
 * builds use both whenever either is used.
 */
void getPrimarySerialPins(int8_t &rxPin, int8_t &txPin);

/**
 * @brief True if this pin is kept for the primary Serial, so no other serial port or I2C can use it: the
 * target's own Serial pins (an output there can still be a servo instead), and in debug builds both UART0 pins
 */
bool isPrimarySerialPin(int8_t pin);

/**
 * @brief Pin of a function the target may give its own pin (an I2C line, Serial2/3 RX or TX): the
 * target's pin if it has one, else the output set to this mode, else UNDEF_PIN. A target pin that is an
 * output set to some other mode is in use as that, so the function doesn't get it.
 */
int8_t getFunctionPin(int8_t targetPin, eServoOutputMode mode);

/**
 * @brief True if a serial port with these pins can run the protocol. CRSF and MAVLink work in either
 * direction, GPS and Scorpion need RX, the others need TX (the half-duplex ones run on it).
 */
bool serialProtocolHasPins(eSerialProtocol protocol, bool hasRx, bool hasTx);
#if defined(PLATFORM_ESP32)
bool serial1ProtocolHasPins(eSerial1Protocol protocol, bool hasRx, bool hasTx);
#endif

#endif
