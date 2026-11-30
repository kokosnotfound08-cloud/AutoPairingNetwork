/**
 * 06_HomeAssistantMqttGateway.ino
 *
 * WiFi + ESP-NOW Gateway Hub optimized for Home Assistant via MQTT Auto-Discovery:
 * - Connects to normal home WiFi with `connectWiFi()` (disables WiFi modem sleep
 *   so 1-ms sleepy sensor bursts are never dropped, and pauses channel scans if
 *   the router drops offline so ESP-NOW stays alive).
 * - Uses `beginGatewayHub()` which enables UplinkQueue buffering + ESP32 FreeRTOS
 *   background pumping so MQTT reconnects never cause sleepy-node ACK timeouts.
 * - Automatically generates Home Assistant MQTT Auto-Discovery payloads for every
 *   metric sent via `apn::Telemetry` AND creates a controllable OLED Switch entity!
 *
 * Compiles out of the box logging MQTT publishes to Serial.
 * Uncomment `#define USE_PUBSUBCLIENT` if you have PubSubClient installed.
 */

#include <AutoPairingNetwork.h>

// #define USE_PUBSUBCLIENT
#ifdef USE_PUBSUBCLIENT
#include <PubSubClient.h>
WiFiClient g_wifiClient;
PubSubClient g_mqtt(g_wifiClient);
#endif

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const char* MQTT_HOST = "192.168.1.100";
const uint16_t MQTT_PORT = 1883;
const char* MQTT_USER = "homeassistant";
const char* MQTT_PASS = "mqtt_password";

const char* HA_DISCOVERY_PREFIX = "homeassistant";
const char* MQTT_BASE_PREFIX = "apn";

enum AppCommand : uint8_t {
    CMD_OLED_POWER = 1
};

AutoPairingNetwork net;

void publishMqtt(const char* topic, const char* payload, bool retained) {
#ifdef USE_PUBSUBCLIENT
    if (g_mqtt.connected()) {
        g_mqtt.publish(topic, payload, retained);
    }
#else
    (void)retained;
    Serial.print(F("[MQTT PUB] "));
    Serial.print(topic);
    Serial.print(F(" => "));
    Serial.println(payload);
#endif
}

// Parse incoming Home Assistant switch command topic: "apn/node_<id>/oled/set"
void handleMqttCommand(const char* topic, const uint8_t* payload, unsigned int len) {
    if (!topic || !payload || len == 0) return;

    const char* nodeTag = strstr(topic, "/node_");
    if (!nodeTag) return;
    uint16_t targetNodeId = static_cast<uint16_t>(atoi(nodeTag + 6));
    if (targetNodeId == 0) return;

    bool turnOn = (len >= 2 && (payload[0] == 'O' || payload[0] == 'o') &&
                   (payload[1] == 'N' || payload[1] == 'n')) ||
                  (payload[0] == '1');

    uint8_t power = turnOn ? 1 : 0;
    apn::DeliveryStatus st = net.sendCommand(targetNodeId, CMD_OLED_POWER, power);
    Serial.print(F("[HA->NODE] Node "));
    Serial.print(targetNodeId);
    Serial.print(F(" OLED="));
    Serial.print(turnOn ? F("ON") : F("OFF"));
    Serial.print(F(" status="));
    Serial.println(static_cast<int>(st));
}

void publishDiscoveryIfNeeded(const apn::UplinkPacket& pkt, const apn::TelemetryView& tv) {
    for (size_t i = 0; i < tv.count; ++i) {
        const apn::DecodedMetric& m = tv.metrics[i];
        uint8_t bit = apn::getStandardMetricMeta(m.type).discoveryBit;
        if (m.type >= apn::METRIC_CUSTOM_FLOAT) {
            bit = static_cast<uint8_t>(16 + (i % 15));
        }
        if (net.isHaMetricDiscovered(pkt.nodeId, bit)) {
            continue;
        }

        char cfgTopic[96];
        char cfgJson[384];
        if (apn::ha::buildDiscoveryTopic(cfgTopic, sizeof(cfgTopic), HA_DISCOVERY_PREFIX, m, pkt.nodeId) > 0 &&
            apn::ha::buildSensorDiscoveryJson(cfgJson, sizeof(cfgJson), MQTT_BASE_PREFIX, pkt.nodeId, pkt.nodeName, m) > 0) {
            publishMqtt(cfgTopic, cfgJson, true);
            net.markHaMetricDiscovered(pkt.nodeId, bit);
        }
    }

    // Also register one remote-control OLED Switch entity per node (bit 30)
    if (!net.isHaMetricDiscovered(pkt.nodeId, 30)) {
        char swTopic[96];
        char swJson[384];
        if (apn::ha::buildSwitchDiscoveryJson(swJson,
                                              sizeof(swJson),
                                              HA_DISCOVERY_PREFIX,
                                              MQTT_BASE_PREFIX,
                                              pkt.nodeId,
                                              pkt.nodeName,
                                              "oled",
                                              "OLED Display",
                                              swTopic,
                                              sizeof(swTopic)) > 0) {
            publishMqtt(swTopic, swJson, true);
            net.markHaMetricDiscovered(pkt.nodeId, 30);
        }
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println(F("=== Home Assistant MQTT Gateway ==="));

    // 1. Connect to normal WiFi with ESP-NOW coexistence enabled
    if (net.connectWiFi(WIFI_SSID, WIFI_PASS)) {
        Serial.println(F("WiFi connected!"));
    } else {
        Serial.println(F("WiFi offline at boot; ESP-NOW active & buffering until WiFi returns."));
    }

    // 2. Start Gateway Hub (auto-syncs router channel, enables UplinkQueue & ESP32 bg task)
    net.beginGatewayHub("home-sensors", "ha-gateway");
    Serial.print(F("Gateway Hub running on WiFi channel "));
    Serial.println(net.getChannel());

#ifdef USE_PUBSUBCLIENT
    g_mqtt.setServer(MQTT_HOST, MQTT_PORT);
    g_mqtt.setBufferSize(512);
    g_mqtt.setCallback(handleMqttCommand);
#else
    (void)MQTT_HOST;
    (void)MQTT_PORT;
    (void)MQTT_USER;
    (void)MQTT_PASS;
    (void)handleMqttCommand;
#endif
}

void loop() {
    // Keeps WiFi reconnect guard & ESP-NOW running (background task also pumps on ESP32)
    net.update();

#ifdef USE_PUBSUBCLIENT
    if (net.isWiFiConnected()) {
        if (!g_mqtt.connected()) {
            if (g_mqtt.connect("apn-ha-gateway", MQTT_USER, MQTT_PASS)) {
                g_mqtt.subscribe("apn/+/+/set");
            }
        }
        g_mqtt.loop();
    }
#endif

    // Drain buffered ESP-NOW telemetry packets and publish to Home Assistant
    apn::UplinkPacket pkt;
    while (net.isWiFiConnected() && net.popUplink(pkt)) {
        apn::TelemetryView tv;
        if (apn::parseTelemetry(pkt.payload, pkt.payloadLen, tv)) {
            publishDiscoveryIfNeeded(pkt, tv);
        }

        char stateTopic[64];
        char stateJson[320];
        if (apn::ha::buildStateTopic(stateTopic, sizeof(stateTopic), MQTT_BASE_PREFIX, pkt.nodeId) > 0 &&
            apn::formatJson(stateJson, sizeof(stateJson), pkt) > 0) {
            publishMqtt(stateTopic, stateJson, false);
        }
    }

    delay(10);
}
