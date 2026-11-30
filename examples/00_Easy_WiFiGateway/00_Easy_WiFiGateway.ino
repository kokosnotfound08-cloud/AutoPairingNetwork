/**
 * 00_Easy_WiFiGateway.ino
 *
 * The easiest possible WiFi + ESP-NOW Gateway Hub!
 * Collects data from all ESP-NOW sensors (even while HTTP uploads block loop()
 * on ESP32!) and automatically forwards them to Home Assistant or a Database.
 *
 * Uncomment whichever destination you want in setup().
 */

#include <AutoPairingNetwork.h>

AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);

    // 1. Connect to normal WiFi AND start Gateway Hub in ONE line!
    net.startGateway("YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD");

    // 2. Pick ONE (or log JSON directly):

    // Option A: Print ready-made JSON to Serial (zero backend needed for testing!)
    net.onJson([](const char* json) {
        Serial.println(json);
    });

    // Option B: Home Assistant Built-in Webhook (ZERO MQTT broker needed!)
    // net.sendToHomeAssistantWebhook("http://homeassistant.local:8123/api/webhook/my_espnow_hook");

    // Option C: Any REST Database / Supabase / Node-RED / Webhook (batched JSON array)
    // net.sendToWebhook("http://192.168.1.50:3000/api/readings", "optional-bearer-token");

    // Option D: InfluxDB v2 Time-Series Database (Line Protocol)
    // net.sendToInfluxDB("http://192.168.1.50:8086/api/v2/write?org=home&bucket=iot", "my-token");
}

void loop() {
    net.update();  // Handles WiFi reconnects, ESP-NOW, and automatic HTTP batch uploads!

    // Example: toggle a remote OLED every 30 seconds
    // if (net.everySeconds(30)) {
    //     net.toggle("oled");
    // }
}
