/**
 * 05_ArduinoWifiUdpNode.ino
 *
 * Demonstrates using AutoPairingNetwork on non-Espressif Arduino WiFi boards
 * such as Arduino UNO R4 WiFi, Nano 33 IoT, MKR WiFi 1010, or Raspberry Pi Pico W.
 *
 * Also works on ESP32/ESP8266 if you define `#define APN_FORCE_UDP_TRANSPORT`
 * BEFORE `#include <AutoPairingNetwork.h>` so both ESP and Arduino WiFi boards
 * can communicate on the same WiFi router / AP!
 */

// Uncomment on ESP32/ESP8266 if you want WiFi UDP instead of native ESP-NOW:
// #define APN_FORCE_UDP_TRANSPORT

#include <AutoPairingNetwork.h>

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

struct SensorReading {
    float temperatureC;
    float humidityPct;
    uint16_t batteryMv;
};

AutoPairingNetwork net;
uint32_t g_lastSendMs = 0;

void setup() {
    Serial.begin(115200);
    delay(500);

    Serial.print(F("Connecting to WiFi "));
    Serial.println(WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    while (WiFi.status() != WL_CONNECTED) {
        delay(400);
        Serial.print('.');
    }
    Serial.println();
    Serial.print(F("Connected! IP="));
    Serial.println(WiFi.localIP());

    net.onCommand([](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        (void)info;
        Serial.print(F("Received command id="));
        Serial.print(cmdId);
        Serial.print(F(" len="));
        Serial.println(len);
        if (cmdId == 1 && len >= 1) {
#ifdef LED_BUILTIN
            pinMode(LED_BUILTIN, OUTPUT);
            digitalWrite(LED_BUILTIN, payload[0] ? HIGH : LOW);
#endif
        }
    });

    // Uses TransportArduinoUdp automatically on Arduino WiFi boards
    net.beginNode("home-sensors", "uno-r4-node");
}

void loop() {
    net.update();

    if (millis() - g_lastSendMs >= 5000UL) {
        g_lastSendMs = millis();
        SensorReading reading = {21.5f, 50.2f, 5000};
        if (net.sendData(reading)) {
            Serial.println(F("UDP telemetry sent to Hub."));
        } else {
            Serial.println(F("Waiting for Hub on LAN..."));
        }
    }
}
