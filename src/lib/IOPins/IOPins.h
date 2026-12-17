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
 * @brief True if an output on this pin may use this mode. Outputs behind output-only buffers can't take a
 * signal in, so they get the servo modes and the transmit side of a serial port, but no serial RX or I2C.
 */
bool isPwmModeAllowed(uint8_t mode, int8_t pin);

/**
 * @brief Put outputs whose mode their pin can't use back to 50Hz (e.g. the defaults' Serial RX or I2C, or
 * modes set before the pins were made output-only), so the outputs, serial ports, Lua and the web UI all
 * see the same mode. Call after loading the config.
 */
void resetDisallowedOutputModes();

/**
 * @brief Pins for the primary Serial: the target's own serial pins, or else the UART0 pins among the
 * outputs that are set to Serial. Either can be UNDEF_PIN.
 */
void getPrimarySerialPins(int8_t &rxPin, int8_t &txPin);

/**
 * @brief True if the primary Serial uses this output pin whatever the outputs are set to, so no
 * other serial port can use it: the target's own Serial pins, and in debug builds both UART0 pins
 */
bool isPrimarySerialPin(int8_t pin);

#if defined(PLATFORM_ESP32)
/**
 * @brief Pin of a secondary serial port (Serial2, Serial3): the target's own pin if it has one, else the
 * output set to this mode, else UNDEF_PIN
 */
int8_t getSecondarySerialPin(int8_t targetPin, eServoOutputMode mode);
#endif

/**
 * @brief True if a serial port with these pins can run the protocol. CRSF and MAVLink work in either
 * direction, GPS and Scorpion need RX, the others need TX (the half-duplex ones run on it).
 */
bool serialProtocolHasPins(eSerialProtocol protocol, bool hasRx, bool hasTx);
#if defined(PLATFORM_ESP32)
bool serial1ProtocolHasPins(eSerial1Protocol protocol, bool hasRx, bool hasTx);
#endif

#endif
