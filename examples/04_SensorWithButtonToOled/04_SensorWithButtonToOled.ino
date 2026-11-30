/**
 * 04_SensorWithButtonToOled.ino
 *
 * Always-on node that:
 * 1) Periodically sends sensor readings to the central Hub.
 * 2) Watches a physical button (GPIO 0 / BOOT button by default) and toggles
 *    the remote "oled-panel" node ON/OFF whenever pressed!
 */

#include <AutoPairingNetwork.h>

struct SensorReading {
    float temperatureC;
    float humidityPct;
    uint16_t batteryMv;
};

enum AppCommand : uint8_t {
    CMD_OLED_POWER = 1
};

const int BUTTON_PIN = 0;  // BOOT button on most ESP32/ESP8266 dev boards

AutoPairingNetwork net;
bool g_remoteOledOn = true;
bool g_lastButton = HIGH;
uint32_t g_lastTelemetryMs = 0;

void setup() {
    Serial.begin(115200);
    delay(300);
    pinMode(BUTTON_PIN, INPUT_PULLUP);

    net.beginNode("home-sensors", "desk-switch");
    Serial.print(F("Node paired="));
    Serial.println(net.isPaired() ? F("YES") : F("NO"));
}

void loop() {
    net.update();

    // 1. Toggle remote OLED on button press (falling edge)
    bool btn = digitalRead(BUTTON_PIN);
    if (g_lastButton == HIGH && btn == LOW) {
        delay(30);  // simple debounce
        if (digitalRead(BUTTON_PIN) == LOW) {
            g_remoteOledOn = !g_remoteOledOn;
            uint8_t power = g_remoteOledOn ? 1 : 0;
            apn::DeliveryStatus st = net.sendCommand("oled-panel", CMD_OLED_POWER, power);
            Serial.print(F("Toggled 'oled-panel' -> "));
            Serial.print(g_remoteOledOn ? F("ON") : F("OFF"));
            Serial.print(F(" status="));
            Serial.println(static_cast<int>(st));
        }
    }
    g_lastButton = btn;

    // 2. Send periodic telemetry to Hub every 10 seconds
    if (millis() - g_lastTelemetryMs >= 10000UL) {
        g_lastTelemetryMs = millis();
        SensorReading reading = {23.4f, 44.0f, 5000};
        if (net.sendData(reading)) {
            Serial.println(F("Sent periodic reading to Hub."));
        }
    }
}
