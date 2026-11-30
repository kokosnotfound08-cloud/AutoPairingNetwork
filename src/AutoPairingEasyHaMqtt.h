#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "AutoPairingProtocol.h"
#include "AutoPairingTelemetry.h"
#include "platform/PlatformHal.h"

namespace apn {

/**
 * 2-line Home Assistant MQTT Auto-Discovery bridge for any PubSubClient-compatible
 * MQTT client (duck-typed template so PubSubClient is NOT required unless used).
 *
 * Usage:
 *   WiFiClient wifi;
 *   PubSubClient mqtt(wifi);
 *   AutoPairingNetwork net;
 *   apn::HomeAssistantMqtt ha(net);
 *
 *   void setup() {
 *     net.startGateway("MyWiFi", "MyPass");
 *     mqtt.setServer("192.168.1.100", 1883);
 *     ha.begin(mqtt, "apn-gateway", "mqtt_user", "mqtt_pass");
 *   }
 *   void loop() {
 *     net.update();
 *     ha.update(mqtt);
 *   }
 */
template <typename NetworkT>
class HomeAssistantMqttBridge {
public:
    HomeAssistantMqttBridge(NetworkT& net,
                            const char* discoveryPrefix = "homeassistant",
                            const char* basePrefix = "apn",
                            const char* switchName = "OLED / Switch")
        : net_(net),
          discoveryPrefix_(discoveryPrefix ? discoveryPrefix : "homeassistant"),
          basePrefix_(basePrefix ? basePrefix : "apn"),
          switchName_(switchName ? switchName : "Switch"),
          clientId_("apn-gateway"),
          user_(nullptr),
          pass_(nullptr),
          lastReconnectMs_(0) {}

    template <typename MqttClient>
    void begin(MqttClient& mqtt,
               const char* clientId = "apn-gateway",
               const char* user = nullptr,
               const char* pass = nullptr) {
        clientId_ = (clientId && clientId[0]) ? clientId : "apn-gateway";
        user_ = user;
        pass_ = pass;
        net_.setUplinkQueueEnabled(true);
        activeInstance() = this;
        mqtt.setBufferSize(512);
        mqtt.setCallback(&HomeAssistantMqttBridge::onMqttMessage);
    }

    template <typename MqttClient>
    void update(MqttClient& mqtt) {
        if (!net_.isWiFiConnected()) {
            return;
        }

        if (!mqtt.connected()) {
            const uint32_t now = hal::millis();
            if ((now - lastReconnectMs_) < 5000u && lastReconnectMs_ != 0u) {
                return;
            }
            lastReconnectMs_ = now;

            bool connected = false;
            if (user_ && user_[0]) {
                connected = mqtt.connect(clientId_, user_, pass_ ? pass_ : "");
            } else {
                connected = mqtt.connect(clientId_);
            }
            if (connected) {
                char subTopic[64];
                snprintf(subTopic, sizeof(subTopic), "%s/+/+/set", basePrefix_);
                mqtt.subscribe(subTopic);
            } else {
                return;
            }
        }

        mqtt.loop();

        UplinkPacket pkt;
        while (mqtt.connected() && net_.popUplink(pkt)) {
            TelemetryView tv;
            if (parseTelemetry(pkt.payload, pkt.payloadLen, tv)) {
                publishDiscovery(mqtt, pkt, tv);
            }

            char stateTopic[64];
            char stateJson[320];
            if (ha::buildStateTopic(stateTopic, sizeof(stateTopic), basePrefix_, pkt.nodeId) > 0u &&
                formatJson(stateJson, sizeof(stateJson), pkt) > 0u) {
                mqtt.publish(stateTopic, stateJson, false);
            }
        }
    }

private:
    static HomeAssistantMqttBridge*& activeInstance() {
        static HomeAssistantMqttBridge* ptr = nullptr;
        return ptr;
    }

    static void onMqttMessage(char* topic, uint8_t* payload, unsigned int len) {
        HomeAssistantMqttBridge* self = activeInstance();
        if (!self || !topic || !payload || len == 0u) {
            return;
        }
        const char* nodeTag = strstr(topic, "/node_");
        if (!nodeTag) {
            return;
        }
        const uint16_t targetNodeId = static_cast<uint16_t>(atoi(nodeTag + 6));
        if (targetNodeId == 0u) {
            return;
        }
        const bool turnOn = (len >= 2u && (payload[0] == 'O' || payload[0] == 'o') &&
                             (payload[1] == 'N' || payload[1] == 'n')) ||
                            (payload[0] == '1');
        self->net_.setSwitch(targetNodeId, turnOn);
    }

    template <typename MqttClient>
    void publishDiscovery(MqttClient& mqtt, const UplinkPacket& pkt, const TelemetryView& tv) {
        for (size_t i = 0; i < tv.count; ++i) {
            const DecodedMetric& m = tv.metrics[i];
            uint8_t bit = getStandardMetricMeta(m.type).discoveryBit;
            if (m.type >= METRIC_CUSTOM_FLOAT) {
                bit = static_cast<uint8_t>(16u + (i % 14u));
            }
            if (net_.isHaMetricDiscovered(pkt.nodeId, bit)) {
                continue;
            }
            char cfgTopic[96];
            char cfgJson[384];
            if (ha::buildDiscoveryTopic(cfgTopic, sizeof(cfgTopic), discoveryPrefix_, m, pkt.nodeId) > 0u &&
                ha::buildSensorDiscoveryJson(cfgJson, sizeof(cfgJson), basePrefix_, pkt.nodeId, pkt.nodeName, m) > 0u) {
                if (mqtt.publish(cfgTopic, cfgJson, true)) {
                    net_.markHaMetricDiscovered(pkt.nodeId, bit);
                }
            }
        }

        // Register one remote Switch entity per node (controls bindPin / onSwitch / OLED!)
        if (!net_.isHaMetricDiscovered(pkt.nodeId, 30u)) {
            char swTopic[96];
            char swJson[384];
            if (ha::buildSwitchDiscoveryJson(swJson,
                                             sizeof(swJson),
                                             discoveryPrefix_,
                                             basePrefix_,
                                             pkt.nodeId,
                                             pkt.nodeName,
                                             "switch",
                                             switchName_,
                                             swTopic,
                                             sizeof(swTopic)) > 0u) {
                if (mqtt.publish(swTopic, swJson, true)) {
                    net_.markHaMetricDiscovered(pkt.nodeId, 30u);
                }
            }
        }
    }

    NetworkT& net_;
    const char* discoveryPrefix_;
    const char* basePrefix_;
    const char* switchName_;
    const char* clientId_;
    const char* user_;
    const char* pass_;
    uint32_t lastReconnectMs_;
};

}  // namespace apn
