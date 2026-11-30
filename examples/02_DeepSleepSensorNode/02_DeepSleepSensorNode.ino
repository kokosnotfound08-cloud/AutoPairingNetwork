/**
 * 02_DeepSleepSensorNode.ino
 *
 * Ultra-low-power deep-sleep sensor node.
 * - First boot: scans channels 1..13, pairs with "home-sensors" Hub, saves
 *   {hubMac, channel, nodeId} in RTC memory (and Flash NVS).
 * - Subsequent wakes: restores from RTC in <1ms with ZERO channel scan,
 *   sends sensor telemetry, receives any queued Hub Mailbox commands inside
 *   the same wake cycle, and goes straight back to deep sleep!
 *
 * Also demonstrates preventSleep() / allowSleep() if a remote command turns
 * a local OLED/indicator ON and asks the node to stay awake temporarily.
 */

#include <AutoPairingNetwork.h>

struct SensorReading {
    float temperatureC;
    float humidityPct;
    uint16_t batteryMv;
};

enum AppCommand : uint8_t {
    CMD_OLED_POWER = 1,
    CMD_OLED_TEXT = 2,
    CMD_SET_INTERVAL = 3
};

// Persist user sleep interval across ESP32 deep sleep in RTC memory (or use default on other boards)
#if defined(ARDUINO_ARCH_ESP32)
RTC_DATA_ATTR uint32_t g_sleepIntervalMs = 15000;
#else
uint32_t g_sleepIntervalMs = 15000;
#endif

AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);
    delay(50);

    // Register command handler BEFORE beginSleepyNode/sendData because queued
    // Mailbox commands may be delivered during pairing or right after DATA_ACK.
    net.onCommand([](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        Serial.print(F("[CMD] From ID="));
        Serial.print(info.srcId);
        Serial.print(F(" cmd="));
        Serial.print(cmdId);
        Serial.println(info.wasQueued ? F(" (from Hub Mailbox)") : F(" (live)"));

        if (cmdId == CMD_SET_INTERVAL) {
            uint32_t nextMs = 0;
            if (apn::unpack(payload, len, nextMs) && nextMs >= 1000) {
                g_sleepIntervalMs = nextMs;
                Serial.print(F("Updated sleep interval to ms="));
                Serial.println(g_sleepIntervalMs);
            }
        } else if (cmdId == CMD_OLED_POWER && len >= 1) {
            bool on = (payload[0] != 0);
            if (on) {
                Serial.println(F("Local OLED ON requested -> staying awake!"));
                net.preventSleep();
            } else {
                Serial.println(F("Local OLED OFF requested -> resuming deep sleep."));
                net.allowSleep();
            }
        }
    });

    // Wake, restore pairing from RTC (or auto-pair on cold boot)
    net.beginSleepyNode("home-sensors", "bedroom-sensor", g_sleepIntervalMs);

    // Replace with real sensor reads (e.g., BME280 / SHT31 / ADC)
    SensorReading reading;
    reading.temperatureC = 22.8f;
    reading.humidityPct = 47.5f;
    reading.batteryMv = 3980;

    if (net.sendData(reading)) {
        Serial.println(F("Telemetry delivered & inbox checked."));
    } else {
        Serial.println(F("Send failed (Hub offline or out of range)."));
    }

    // Enter deep sleep unless a remote command called net.preventSleep()
    if (!net.deepSleep(g_sleepIntervalMs)) {
        Serial.println(F("Deep sleep prevented by active command; running loop()."));
    }
}

void loop() {
    // Only reached when sleep is prevented (e.g. OLED kept ON)
    net.update();

    if (!net.isSleepPrevented()) {
        net.deepSleep(g_sleepIntervalMs);
    }
    delay(20);
}
