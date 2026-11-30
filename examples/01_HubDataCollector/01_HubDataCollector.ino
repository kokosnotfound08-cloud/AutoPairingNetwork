/**
 * 01_HubDataCollector.ino
 *
 * Central Hub that collects telemetry from any number of always-on or
 * deep-sleep nodes on the "home-sensors" network, and lets you send remote
 * commands (such as turning an OLED display ON or OFF) via the Serial Monitor.
 *
 * Serial Monitor commands (115200 baud):
 *   on    -> Turns ON OLED on node "oled-panel"
 *   off   -> Turns OFF OLED on node "oled-panel"
 *   sleep -> Queues a 30s wake interval update for "bedroom-sensor"
 *   list  -> Prints all paired nodes and pending mailbox commands
 */

#include <AutoPairingNetwork.h>

// Shared application telemetry struct (keep identical across Hub & Sensors)
struct SensorReading {
    float temperatureC;
    float humidityPct;
    uint16_t batteryMv;
};

// Shared application command IDs
enum AppCommand : uint8_t {
    CMD_OLED_POWER = 1,
    CMD_OLED_TEXT = 2,
    CMD_SET_INTERVAL = 3
};

AutoPairingNetwork net;

void printMac(const uint8_t mac[6]) {
    for (int i = 0; i < 6; ++i) {
        if (i > 0) Serial.print(':');
        if (mac[i] < 16) Serial.print('0');
        Serial.print(mac[i], HEX);
    }
}

void printDeliveryStatus(apn::DeliveryStatus status) {
    switch (status) {
        case apn::DELIVERED_NOW:
            Serial.println(F("DELIVERED_NOW"));
            break;
        case apn::QUEUED_FOR_WAKE:
            Serial.println(F("QUEUED_FOR_WAKE (stored in Hub Mailbox)"));
            break;
        case apn::FAILED_NOT_PAIRED:
            Serial.println(F("FAILED_NOT_PAIRED"));
            break;
        case apn::FAILED_UNREACHABLE:
            Serial.println(F("FAILED_UNREACHABLE"));
            break;
        case apn::FAILED_QUEUE_FULL:
            Serial.println(F("FAILED_QUEUE_FULL"));
            break;
        case apn::FAILED_PAYLOAD_TOO_LARGE:
            Serial.println(F("FAILED_PAYLOAD_TOO_LARGE"));
            break;
        default:
            Serial.println(F("FAILED_TX_ERROR"));
            break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println(F("=== AutoPairingNetwork Hub ==="));

    // Handle incoming sensor telemetry
    net.onData([](const apn::PacketInfo& info, const uint8_t* data, size_t len) {
        SensorReading reading;
        if (apn::unpack(data, len, reading)) {
            Serial.print(F("[DATA] From "));
            Serial.print(info.srcName[0] ? info.srcName : "unnamed");
            Serial.print(F(" (ID="));
            Serial.print(info.srcId);
            Serial.print(F(", RSSI="));
            Serial.print(info.rssi);
            Serial.print(F(" dBm): T="));
            Serial.print(reading.temperatureC, 1);
            Serial.print(F("C H="));
            Serial.print(reading.humidityPct, 1);
            Serial.print(F("% Bat="));
            Serial.print(reading.batteryMv);
            Serial.println(F("mV"));
        } else {
            Serial.print(F("[DATA] Raw "));
            Serial.print(len);
            Serial.print(F(" bytes from ID="));
            Serial.println(info.srcId);
        }
    });

    // Log whenever a node pairs or wakes
    net.onPeerEvent([](const apn::NodeInfo& node) {
        Serial.print(F("[PAIR] Node "));
        Serial.print(node.name[0] ? node.name : "unnamed");
        Serial.print(F(" ID="));
        Serial.print(node.nodeId);
        Serial.print(node.sleepy ? F(" [SLEEPY] MAC=") : F(" [ALWAYS-ON] MAC="));
        printMac(node.mac);
        Serial.println();
    });

    // Start Hub on WiFi channel 6 (nodes automatically discover this channel)
    if (!net.beginHub("home-sensors", 6, "main-hub")) {
        Serial.println(F("Failed to start Hub!"));
        return;
    }

    uint8_t myMac[6];
    net.getLocalMac(myMac);
    Serial.print(F("Hub ready on channel "));
    Serial.print(net.getChannel());
    Serial.print(F(", MAC="));
    printMac(myMac);
    Serial.println();
    Serial.println(F("Type 'on', 'off', 'sleep', or 'list' in Serial Monitor."));
}

void loop() {
    net.update();

    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        cmd.trim();

        if (cmd.equalsIgnoreCase("on")) {
            uint8_t power = 1;
            Serial.print(F("Sending OLED ON to 'oled-panel': "));
            printDeliveryStatus(net.sendCommand("oled-panel", CMD_OLED_POWER, power));
        } else if (cmd.equalsIgnoreCase("off")) {
            uint8_t power = 0;
            Serial.print(F("Sending OLED OFF to 'oled-panel': "));
            printDeliveryStatus(net.sendCommand("oled-panel", CMD_OLED_POWER, power));
        } else if (cmd.equalsIgnoreCase("sleep")) {
            uint32_t newIntervalMs = 30000;
            Serial.print(F("Setting wake interval on 'bedroom-sensor': "));
            printDeliveryStatus(net.sendCommand("bedroom-sensor", CMD_SET_INTERVAL, newIntervalMs));
        } else if (cmd.equalsIgnoreCase("list")) {
            Serial.print(F("Paired nodes: "));
            Serial.println(net.nodeCount());
            for (size_t i = 0; i < net.nodeCount(); ++i) {
                const apn::NodeInfo* n = net.getNodeByIndex(i);
                if (!n) continue;
                Serial.print(F("  - ID="));
                Serial.print(n->nodeId);
                Serial.print(F(" name="));
                Serial.print(n->name[0] ? n->name : "-");
                Serial.print(n->sleepy ? F(" [sleepy]") : F(" [always-on]"));
                Serial.print(F(" pendingCmds="));
                Serial.println(net.pendingMailboxCount(n->nodeId));
            }
        }
    }
}
