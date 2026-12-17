#include "IOPins.h"

#if defined(TARGET_RX)

/**
 * @brief Whether pin can be a function that the target may give its own pin: only that pin if it has one,
 * else any pin the primary Serial doesn't always use
 */
static bool offeredOn(int8_t pin, int8_t targetPin)
{
    return targetPin != UNDEF_PIN ? pin == targetPin : !isPrimarySerialPin(pin);
}

uint16_t getOutputFeatures(uint8_t ch)
{
    const int8_t pin = GPIO_PIN_PWM_OUTPUTS[ch];
    uint16_t features = 0;

    if (pin == U0TXD_GPIO_NUM)
        features |= OUTPUT_FEATURE_SERIAL_TX;
    else if (pin == U0RXD_GPIO_NUM)
        features |= OUTPUT_FEATURE_SERIAL_RX;

    if (offeredOn(pin, GPIO_PIN_SCL))
        features |= OUTPUT_FEATURE_I2C_SCL;
    if (offeredOn(pin, GPIO_PIN_SDA))
        features |= OUTPUT_FEATURE_I2C_SDA;

#if defined(PLATFORM_ESP32)
    if (pin != 0) // DShot doesn't work on GPIO0
        features |= OUTPUT_FEATURE_DSHOT;

    if (offeredOn(pin, GPIO_PIN_SERIAL1_RX))
        features |= OUTPUT_FEATURE_SERIAL2_RX;
    if (offeredOn(pin, GPIO_PIN_SERIAL1_TX))
        features |= OUTPUT_FEATURE_SERIAL2_TX;
#if defined(HAS_SERIAL3)
    if (offeredOn(pin, GPIO_PIN_SERIAL2_RX))
        features |= OUTPUT_FEATURE_SERIAL3_RX;
    if (offeredOn(pin, GPIO_PIN_SERIAL2_TX))
        features |= OUTPUT_FEATURE_SERIAL3_TX;
#endif
#endif

    if (OPT_PWM_OUT_ONLY)
    {
        // Behind output-only buffers the pins can't take a signal in
        features &= ~(OUTPUT_FEATURE_SERIAL_RX | OUTPUT_FEATURE_I2C_SCL | OUTPUT_FEATURE_I2C_SDA |
                      OUTPUT_FEATURE_SERIAL2_RX | OUTPUT_FEATURE_SERIAL3_RX);
    }
    return features;
}

bool isOutputModeAllowed(uint8_t ch, uint8_t mode)
{
    uint16_t needs;
    switch (mode)
    {
        case somDShot:
        case somDShot3D:
            needs = OUTPUT_FEATURE_DSHOT; break;
        case somSerial:
            // RX or TX by the pin it is on
            needs = OUTPUT_FEATURE_SERIAL_TX | OUTPUT_FEATURE_SERIAL_RX; break;
        case somSCL:
            needs = OUTPUT_FEATURE_I2C_SCL; break;
        case somSDA:
            needs = OUTPUT_FEATURE_I2C_SDA; break;
        case somSerial1RX:
            needs = OUTPUT_FEATURE_SERIAL2_RX; break;
        case somSerial1TX:
            needs = OUTPUT_FEATURE_SERIAL2_TX; break;
        case somSerial2RX:
            needs = OUTPUT_FEATURE_SERIAL3_RX; break;
        case somSerial2TX:
            needs = OUTPUT_FEATURE_SERIAL3_TX; break;
        default:
            // The servo modes, but not the unsupported somPwm or unknown modes
            return mode < somDShot;
    }
    return (getOutputFeatures(ch) & needs) != 0;
}

void resetDisallowedOutputModes()
{
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        rx_config_pwm_t pwm = *config.GetPwmChannel(ch);
        if (!isOutputModeAllowed(ch, pwm.getMode()))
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

int8_t getFunctionPin(int8_t targetPin, eServoOutputMode mode)
{
    int8_t pin = targetPin;
    for (uint8_t ch = 0; ch < GPIO_PIN_PWM_OUTPUTS_COUNT; ch++)
    {
        const bool isMode = config.GetPwmChannel(ch)->getMode() == mode;
        if (targetPin != UNDEF_PIN && GPIO_PIN_PWM_OUTPUTS[ch] == targetPin && !isMode)
        {
            return UNDEF_PIN;
        }
        if (targetPin == UNDEF_PIN && isMode)
        {
            pin = GPIO_PIN_PWM_OUTPUTS[ch];
        }
    }
    return pin;
}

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
