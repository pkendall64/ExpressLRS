#include "IOPins.h"

#if defined(TARGET_RX)

bool isPwmModeAllowed(uint8_t mode, int8_t pin)
{
    if (!OPT_PWM_OUT_ONLY || mode < somSerial)
    {
        return true;
    }
    // somSerial is RX or TX by the pin it is on
    return (mode == somSerial && pin == U0TXD_GPIO_NUM) || mode == somSerial1TX || mode == somSerial2TX;
}

void resetDisallowedOutputModes()
{
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        rx_config_pwm_t pwm = *config.GetPwmChannel(ch);
        if (!isPwmModeAllowed(pwm.getMode(), GPIO_PIN_PWM_OUTPUTS[ch]))
        {
            pwm.setMode(som50Hz);
            config.SetPwmChannelRaw(ch, pwm.raw);
        }
    }
    config.Commit();
}

/**
 * @brief Pins for the primary Serial: the target's own serial pins, or else the UART0 pins among the
 * outputs that are set to Serial. Either of those can be on its own, so a protocol that only needs
 * one direction leaves the other pin free as an output.
 */
void getPrimarySerialPins(int8_t &rxPin, int8_t &txPin)
{
    rxPin = GPIO_PIN_RCSIGNAL_RX;
    txPin = GPIO_PIN_RCSIGNAL_TX;
    if (rxPin != UNDEF_PIN || txPin != UNDEF_PIN || !OPT_HAS_SERVO_OUTPUT)
    {
        return;
    }

    for (int ch = 0 ; ch < GPIO_PIN_PWM_OUTPUTS_COUNT ; ch++)
    {
        if (config.GetPwmChannel(ch)->getMode() != somSerial)
        {
            continue;
        }
        if (GPIO_PIN_PWM_OUTPUTS[ch] == U0RXD_GPIO_NUM)
        {
            rxPin = U0RXD_GPIO_NUM;
        }
        else if (GPIO_PIN_PWM_OUTPUTS[ch] == U0TXD_GPIO_NUM)
        {
            txPin = U0TXD_GPIO_NUM;
        }
    }

#if defined(DEBUG_LOG) || defined(DEBUG_RCVR_LINKSTATS)
    // Logging needs the TX pin, and the outputs leave both UART0 pins alone in debug builds
    if (rxPin != UNDEF_PIN || txPin != UNDEF_PIN)
    {
        rxPin = U0RXD_GPIO_NUM;
        txPin = U0TXD_GPIO_NUM;
    }
#endif
}

bool isPrimarySerialPin(int8_t pin)
{
    if (pin == UNDEF_PIN)
    {
        return false;
    }
#if defined(DEBUG_LOG) || defined(DEBUG_RCVR_LINKSTATS)
    // Logging keeps both UART0 pins (see getPrimarySerialPins())
    if (pin == U0RXD_GPIO_NUM || pin == U0TXD_GPIO_NUM)
    {
        return true;
    }
#endif
    // UART0 always starts on the target's own Serial pins (see getPrimarySerialPins())
    return pin == GPIO_PIN_RCSIGNAL_RX || pin == GPIO_PIN_RCSIGNAL_TX;
}

#if defined(PLATFORM_ESP32)
int8_t getSecondarySerialPin(int8_t targetPin, eServoOutputMode mode)
{
    if (targetPin != UNDEF_PIN)
    {
        return targetPin;
    }
    int8_t pin = UNDEF_PIN;
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        if (config.GetPwmChannel(ch)->getMode() == mode)
        {
            pin = GPIO_PIN_PWM_OUTPUTS[ch];
        }
    }
    return pin;
}
#endif

bool serialProtocolHasPins(eSerialProtocol protocol, bool hasRx, bool hasTx)
{
    switch (protocol)
    {
        case PROTOCOL_CRSF:
        case PROTOCOL_INVERTED_CRSF:
        case PROTOCOL_MAVLINK:
            // Bidirectional, but either direction alone is still useful
            return hasRx || hasTx;
        case PROTOCOL_GPS:
        case PROTOCOL_SCORPION_TLM:
            // RX is required. GPS also uses TX when there is one, to configure the module.
            return hasRx;
        case PROTOCOL_HOTT_TLM:
#if defined(PLATFORM_ESP32)
            // Half-duplex on the TX pin
            return hasTx;
#else
            // No pin switching on the ESP8266, TX and RX are joined externally
            return hasRx && hasTx;
#endif
        default:
            // Transmit only (SBUS, SUMD, DJI RS Pro, DisplayPort)
            return hasTx;
    }
}

#if defined(PLATFORM_ESP32)
bool serial1ProtocolHasPins(eSerial1Protocol protocol, bool hasRx, bool hasTx)
{
    switch (protocol)
    {
        case PROTOCOL_SERIAL1_OFF:
            return true;
        case PROTOCOL_SERIAL1_CRSF:
        case PROTOCOL_SERIAL1_INVERTED_CRSF:
            // Bidirectional, but either direction alone is still useful
            return hasRx || hasTx;
        case PROTOCOL_SERIAL1_GPS:
        case PROTOCOL_SERIAL1_SCORPION_TLM:
            // RX is required. GPS also uses TX when assigned, to configure the module (UBX, baud, rate),
            // but detects baud rate and NMEA/UBX by listening alone. Scorpion only receives.
            return hasRx;
        default:
            // Transmit only (SBUS, SUMD, DisplayPort) or half-duplex on the TX pin (HoTT, Tramp, SmartAudio)
            return hasTx;
    }
}
#endif

#endif
