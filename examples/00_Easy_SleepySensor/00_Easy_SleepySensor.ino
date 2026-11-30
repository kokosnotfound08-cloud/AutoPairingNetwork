/**
 * 00_Easy_SleepySensor.ino
 *
 * The easiest possible deep-sleep battery sensor!
 * - Zero MAC addresses, zero structs, zero command enums, zero RTC boilerplate.
 * - Automatically pairs on first boot, wakes from RTC in <1 ms afterward,
 *   sends temperature/humidity/battery, applies any remote sleep interval
 *   changes from `net.setSleepSeconds("bedroom", ...)`, and sleeps again.
 */

#include <AutoPairingNetwork.h>

AutoPairingNetwork net;

void setup() {
    net.startSleepy("bedroom");

    // Replace constants with your real sensor readings (BME280, DHT22, ADC...)
    net.reading()
        .temperature(22.8f)
        .humidity(48.5f)
        .batteryPct(92)
        .sendAndSleep(60);  // Sends data, checks queued commands, deep-sleeps 60s
}

void loop() {
    // Only runs if a remote command called preventSleep() (e.g. keepAwakeWhenOn)
    net.update();
}
