/**
 * 07_DatabaseHttpBatchGateway.ino
 *
 * WiFi + ESP-NOW Gateway Hub optimized for sending collected sensor data to a
 * Database or Cloud Backend:
 * - Supports batched JSON arrays (`apn::formatJsonBatch`) for REST APIs,
 *   Supabase / PostgREST (PostgreSQL), Firebase, Node-RED, or custom webhooks.
 * - Supports InfluxDB v1/v2 Line Protocol (`apn::formatInfluxLine`) for time-series DBs.
 * - On ESP32, `beginGatewayHub()` automatically runs ESP-NOW in a FreeRTOS
 *   background task so sleepy battery sensors receive their ACK in <10 ms even
 *   while `loop()` spends 500+ ms waiting on an HTTPS database POST!
 *
 * Compiles out of the box printing HTTP batches to Serial.
 * Uncomment `#define USE_ESP_HTTPCLIENT` on ESP32/ESP8266 to perform live HTTP POSTs.
 */

#include <AutoPairingNetwork.h>

// #define USE_ESP_HTTPCLIENT
// #define USE_INFLUXDB_FORMAT

#ifdef USE_ESP_HTTPCLIENT
#if defined(ARDUINO_ARCH_ESP32)
#include <HTTPClient.h>
#elif defined(ARDUINO_ARCH_ESP8266)
#include <ESP8266HTTPClient.h>
#endif
#endif

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* DB_ENDPOINT_URL = "http://192.168.1.50:3000/api/readings";
const char* DB_API_TOKEN = "YOUR_API_TOKEN";

const uint32_t FLUSH_INTERVAL_MS = 5000;
const size_t MAX_BATCH_ITEMS = 10;

AutoPairingNetwork net;
uint32_t g_lastFlushMs = 0;

bool postToDatabase(const char* contentType, const char* body, size_t bodyLen) {
#ifdef USE_ESP_HTTPCLIENT
    HTTPClient http;
    WiFiClient client;
    if (!http.begin(client, DB_ENDPOINT_URL)) {
        return false;
    }
    http.addHeader("Content-Type", contentType);
    http.addHeader("Authorization", String("Bearer ") + DB_API_TOKEN);
    int code = http.POST(reinterpret_cast<const uint8_t*>(body), bodyLen);
    http.end();
    Serial.print(F("[HTTP] Status="));
    Serial.println(code);
    return code >= 200 && code < 300;
#else
    (void)DB_ENDPOINT_URL;
    (void)DB_API_TOKEN;
    Serial.print(F("[DB POST] Content-Type: "));
    Serial.print(contentType);
    Serial.print(F(" ("));
    Serial.print(bodyLen);
    Serial.println(F(" bytes)"));
    Serial.println(body);
    return true;
#endif
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println(F("=== Database HTTP Batch Gateway ==="));

    // 1. Connect to normal WiFi with modem sleep disabled & scan guard active
    net.connectWiFi(WIFI_SSID, WIFI_PASS);

    // 2. Start Gateway Hub with UplinkQueue + ESP32 FreeRTOS background task
    net.beginGatewayHub("home-sensors", "db-gateway");
    Serial.print(F("Gateway Hub ready on channel "));
    Serial.println(net.getChannel());
}

void loop() {
    net.update();

    const bool dueByTime = (millis() - g_lastFlushMs) >= FLUSH_INTERVAL_MS;
    const bool dueBySize = net.uplinkCount() >= MAX_BATCH_ITEMS;

    if (net.isWiFiConnected() && net.uplinkCount() > 0 && (dueByTime || dueBySize)) {
        g_lastFlushMs = millis();

#ifdef USE_INFLUXDB_FORMAT
        // Send one InfluxDB Line Protocol batch (newline-delimited lines)
        char body[1024];
        size_t pos = 0;
        apn::UplinkPacket pkt;
        while (net.peekUplink(pkt)) {
            char line[256];
            size_t lineLen = apn::formatInfluxLine(line, sizeof(line), "espnow_sensors", pkt);
            if (lineLen == 0 || pos + lineLen + 2 >= sizeof(body)) {
                break;
            }
            memcpy(body + pos, line, lineLen);
            pos += lineLen;
            body[pos++] = '\n';
            body[pos] = '\0';
            net.dropUplink();
        }
        if (pos > 0) {
            postToDatabase("text/plain; charset=utf-8", body, pos);
        }
#else
        // Send one batched JSON array `[ {...}, {...} ]` to REST / PostgREST / Supabase
        char jsonBatch[1536];
        size_t itemCount = 0;
        size_t len = apn::formatJsonBatch(jsonBatch, sizeof(jsonBatch), net, MAX_BATCH_ITEMS, &itemCount);
        if (len > 0) {
            Serial.print(F("Flushing "));
            Serial.print(itemCount);
            Serial.println(F(" buffered readings..."));
            postToDatabase("application/json", jsonBatch, len);
        }
#endif
    }

    delay(10);
}
