#include "targets.h"
#include "common.h"
#include "config.h"
#include "IOPins.h"
#include "logging.h"

#include <functional>
#include <Wire.h>

static const int maxDeferredFunctions = 3;

struct deferred_t {
    unsigned long started;
    unsigned long timeout;
    std::function<void()> function;
};

static deferred_t deferred[maxDeferredFunctions] = {
    {0, 0, nullptr},
    {0, 0, nullptr},
    {0, 0, nullptr},
};

boolean i2c_enabled = false;
static unsigned long rebootTime_Ms = 0;

static void setupWire()
{
#if defined(TARGET_RX)
    const int8_t gpio_scl = getFunctionPin(GPIO_PIN_SCL, somSCL);
    const int8_t gpio_sda = getFunctionPin(GPIO_PIN_SDA, somSDA);
#else
    const int8_t gpio_scl = GPIO_PIN_SCL;
    const int8_t gpio_sda = GPIO_PIN_SDA;
#endif
    if(gpio_sda != UNDEF_PIN && gpio_scl != UNDEF_PIN)
    {
        DBGLN("Starting wire on SCL %d, SDA %d", gpio_scl, gpio_sda);
        // ESP hopes to get Wire::begin(int, int)
        // ESP32 hopes to get Wire::begin(int = -1, int = -1, uint32 = 0)
        Wire.begin(gpio_sda, gpio_scl);
        Wire.setClock(400000);
        i2c_enabled = true;
    }
}

void setupTargetCommon()
{
    setupWire();
}

void deferExecutionMicros(unsigned long us, std::function<void()> f)
{
    for (int i=0 ; i<maxDeferredFunctions ; i++)
    {
        if (deferred[i].function == nullptr)
        {
            deferred[i].started = micros();
            deferred[i].timeout = us;
            deferred[i].function = f;
            return;
        }
    }

    // Bail out, there are no slots available!
    DBGLN("No more deferred function slots available!");
}

void executeDeferredFunction(unsigned long now)
{
    // execute deferred function if its time has elapsed
    for (int i=0 ; i<maxDeferredFunctions ; i++)
    {
        if (deferred[i].function != nullptr && (now - deferred[i].started) > deferred[i].timeout)
        {
            deferred[i].function();
            deferred[i].function = nullptr;
        }
    }
}

/***
 * @brief Set a time in milliseconds to reboot the MCU from the main loop thread
 * */
void scheduleRebootTime(unsigned long inMs)
{
    rebootTime_Ms = millis() + inMs;
}

/**
 * @brief Call from the main thread to check if it is time to reboot. May not return.
 */
void checkRebootTime(unsigned long now)
{
    // If the reboot time is set and the current time is past the reboot time then reboot.
    // Wait for any pending config change to be committed first
    if (rebootTime_Ms != 0 && !config.IsModified() && now > rebootTime_Ms ) {
        ESP.restart();
    }
}
#if defined(PLATFORM_ESP32) && !defined(DEBUG_LOG)
#include <esp_log.h>
#include "esp32-hal-uart.h"

// Keep the serial port quiet unless this is a debug build. The UART0 TX pin can be a
// serial protocol or PWM output, so log messages from the framework go to whatever is
// connected there. This runs before the other constructors and before the ESP-IDF
// components (e.g. the core dump check) start, so only the ROM boot banner gets through.
__attribute__((constructor(101))) static void silenceFrameworkLogging()
{
    // ets_printf/esp_rom_printf: Arduino log_x() and early ESP-IDF messages
    uartSetDebug(nullptr);
    // ESP_LOGx from ESP-IDF components
    esp_log_level_set("*", ESP_LOG_NONE);
}
#endif
