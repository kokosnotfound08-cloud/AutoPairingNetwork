#pragma once

#include <stdint.h>

#if defined(ARDUINO)
#include <Arduino.h>
#endif

#if defined(ARDUINO_ARCH_ESP32)
#include <esp_sleep.h>
#endif

#if defined(APN_HOST_TEST_HAL)
extern uint32_t apnHostMillis();
extern void apnHostYield();
extern void apnHostDelayMs(uint32_t ms);
extern void apnHostDeepSleep(uint32_t ms);
#endif

namespace apn {
namespace hal {

inline uint32_t millis() {
#if defined(ARDUINO)
    return static_cast<uint32_t>(::millis());
#elif defined(APN_HOST_TEST_HAL)
    return apnHostMillis();
#elif defined(APN_CUSTOM_MILLIS_FN)
    return APN_CUSTOM_MILLIS_FN();
#else
    return 0;
#endif
}

inline void yield() {
#if defined(ARDUINO)
    ::yield();
#elif defined(APN_HOST_TEST_HAL)
    apnHostYield();
#elif defined(APN_CUSTOM_YIELD_FN)
    APN_CUSTOM_YIELD_FN();
#endif
}

inline void delayMs(uint32_t ms) {
#if defined(ARDUINO)
    ::delay(ms);
#elif defined(APN_HOST_TEST_HAL)
    apnHostDelayMs(ms);
#elif defined(APN_CUSTOM_DELAY_FN)
    APN_CUSTOM_DELAY_FN(ms);
#else
    (void)ms;
#endif
}

inline void deepSleep(uint32_t durationMs) {
#if defined(ARDUINO_ARCH_ESP32)
    if (durationMs > 0u) {
        esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(durationMs) * 1000ULL);
    }
    esp_deep_sleep_start();
#elif defined(ARDUINO_ARCH_ESP8266)
    ESP.deepSleep(static_cast<uint64_t>(durationMs) * 1000ULL);
#elif defined(APN_HOST_TEST_HAL)
    apnHostDeepSleep(durationMs);
#elif defined(APN_CUSTOM_DEEPSLEEP_FN)
    APN_CUSTOM_DEEPSLEEP_FN(durationMs);
#else
    if (durationMs > 0u) {
        delayMs(durationMs);
    }
#endif
}

}  // namespace hal
}  // namespace apn
