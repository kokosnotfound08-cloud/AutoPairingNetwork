# AutoPairingNetwork

![Made by AI](https://img.shields.io/badge/Made%20by-AI-7C3AED) ![License: MIT](https://img.shields.io/badge/License-MIT-blue) ![Arduino & PlatformIO](https://img.shields.io/badge/Arduino%20%7C-PlatformIO-00979D)

> **Note:** This library, its examples, and its documentation were created with AI assistance.

A zero-configuration, deep-sleep-friendly **ESP-NOW & WiFi UDP auto-pairing networking library** for **ESP32**, **ESP8266**, **Arduino WiFi boards** (UNO R4 WiFi, Nano 33 IoT, MKR WiFi 1010, RP2040 Pico W), and **custom transports** (LoRa, nRF24L01, UART/RS-485).

Compatible with both **Arduino IDE** and **PlatformIO**.

> **Full Manual & All Examples**: See [DOCUMENTATION.md](DOCUMENTATION.md) or the printable PDF manual [DOCUMENTATION.pdf](DOCUMENTATION.pdf) for the complete API reference, wire protocol specification, architecture diagrams, troubleshooting guide, and all annotated examples in one document.

---

## Features

- **Zero Hardcoded MAC Addresses**: Nodes automatically scan WiFi channels (`1..13`), discover the Hub matching their `networkName`, and receive a deterministic collision-free `nodeId`.
- **Central Hub Data Collection (`ROLE_HUB`)**: Collect typed `struct` or raw telemetry from many nodes with automatic LRU hardware peer eviction (supports >20 nodes cleanly on ESP32), duplicate suppression, and node registry by ID or name.
- **Deep-Sleep Friendly (`ROLE_SLEEPY_NODE`)**:
  - Stores `{hubMac, channel, assignedNodeId, seq, failCount}` in CRC32-protected **RTC memory** (`RTC_DATA_ATTR` on ESP32, `rtcUserMemory` on ESP8266) + optional NVS/EEPROM flash backup.
  - Warm wakes skip channel scanning completely for sub-15 ms wake-send-sleep battery cycles.
  - Automatically re-pairs if the Hub changes WiFi channels while a node was sleeping.
- **Remote Node Control (e.g. OLED ON/OFF, relays, config updates)**:
  - **Always-On Nodes (`ROLE_NODE`)**: Commands delivered immediately (`DELIVERED_NOW`).
  - **Sleeping Nodes (`ROLE_SLEEPY_NODE`)**: Commands are automatically queued in the **Hub Mailbox** (`QUEUED_FOR_WAKE`) and delivered immediately after `DATA_ACK` (or `checkInbox()`) on the node's next wake—with `preventSleep()` / `allowSleep()` if a command enables a local display or peripheral.
  - **Node-to-Node Commands**: Any node can send a command to another node by ID or name (e.g. `"oled-panel"`), routed transparently through the Hub or directly if cached.
- **WiFi + Database & Home Assistant Optimized**:
  - `beginGatewayHub()` + `connectWiFi()` disable WiFi modem power save (`WIFI_PS_NONE` / `NONE_SLEEP_T`) so 1-ms sleepy-sensor bursts are never dropped between router DTIM beacons, auto-sync the Hub's channel with the connected router (including roaming), and prevent continuous STA scan blackholes when the router drops offline.
  - Built-in **`UplinkQueue`** ring buffer + **ESP32 FreeRTOS background task** keep ESP-NOW ACKs and Mailbox commands sub-10 ms even while `loop()` blocks inside slow HTTPS / Database / MQTT calls.
  - Zero-dependency **`apn::Telemetry`** builder + **JSON**, **Batched JSON Array**, **InfluxDB Line Protocol**, and **Home Assistant MQTT Auto-Discovery** formatters (`apn::formatJson`, `apn::formatJsonBatch`, `apn::formatInfluxLine`, `apn::ha::*`).
- **Multi-Board & Custom Transports**:
  - Native **ESP-NOW** on ESP32 (IDF 4.x, 5.0–5.4, and 5.5+) and ESP8266.
  - **WiFi UDP** (`TransportArduinoUdp`) on Arduino UNO R4 WiFi, Nano 33 IoT, MKR WiFi 1010, Pico W, or any board with `<WiFiUdp.h>`.
  - **`DualTransport`**: Bridge ESP-NOW sensors and Arduino WiFi UDP boards on a single ESP32 Hub.
  - **`ITransport` / `CallbackTransport`**: Plug in LoRa, nRF24L01, or serial links with minimal boilerplate.

---

## Installation

### Arduino IDE
1. Download or clone this repository into your Arduino `libraries` folder as `AutoPairingNetwork` (or use **Sketch → Include Library → Add .ZIP Library...**).
2. Include `#include <AutoPairingNetwork.h>` in your sketch.

### PlatformIO
Add to `platformio.ini`:

```ini
lib_deps =
    https://github.com/kokosnotfound08-cloud/AutoPairingNetwork.git
    ; or local folder: file://path/to/auto_pairing_network
```

---

## Ultra-Easy Quick Start (8–10 Lines Each!)

No hardcoded MAC addresses, no C++ structs, no command enums, and no `millis()` timers required:

### 1. WiFi Gateway Hub → Home Assistant or Database

```cpp
#include <AutoPairingNetwork.h>
AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);
    net.startGateway("MyWiFi", "MyPassword");

    // Pick ONE (or log JSON to Serial):
    net.onJson([](const char* json) { Serial.println(json); });
    // net.sendToHomeAssistantWebhook("http://homeassistant.local:8123/api/webhook/espnow_hook");
    // net.sendToWebhook("http://192.168.1.50:3000/api/readings", "optional-token");
    // net.sendToInfluxDB("http://192.168.1.50:8086/api/v2/write?org=home&bucket=iot", "token");
}

void loop() {
    net.update();  // Collects ESP-NOW in background & auto-uploads over WiFi!
    // if (net.everySeconds(30)) net.toggle("oled");
}
```

### 2. Deep-Sleep Battery Sensor

```cpp
#include <AutoPairingNetwork.h>
AutoPairingNetwork net;

void setup() {
    net.startSleepy("bedroom");
    net.reading()
        .temperature(22.8f)
        .humidity(48.5f)
        .batteryPct(92)
        .sendAndSleep(60);  // Auto-pairs, sends, checks Mailbox, deep-sleeps 60s!
}

void loop() {}
```

### 3. Remote OLED / Relay Node (Turn ON/OFF from Anywhere)

```cpp
#include <AutoPairingNetwork.h>
AutoPairingNetwork net;

void setup() {
    net.bindPin(LED_BUILTIN);  // Auto-drives GPIO on net.turnOn("oled") / turnOff / toggle!
    net.onSwitch([](bool on) { /* display.ssd1306_command(on ? DISPLAYON : DISPLAYOFF); */ });
    net.onText([](const char* msg) { Serial.println(msg); });
    net.startNode("oled");
}

void loop() { net.update(); }
```

### 4. Home Assistant MQTT Auto-Discovery (with `PubSubClient`)

```cpp
#include <PubSubClient.h>
#include <AutoPairingNetwork.h>

WiFiClient wifi;
PubSubClient mqtt(wifi);
AutoPairingNetwork net;
apn::HomeAssistantMqtt ha(net);

void setup() {
    net.startGateway("MyWiFi", "MyPassword");
    mqtt.setServer("192.168.1.100", 1883);
    ha.begin(mqtt, "apn-gateway", "mqtt_user", "mqtt_pass");
}

void loop() {
    net.update();
    ha.update(mqtt);  // Auto-discovers sensors + OLED switch & publishes JSON!
}
```

> Need custom binary structs, raw `onData`/`onCommand`, or full configuration control? Every low-level API (`beginHub`, `beginNode`, `beginSleepyNode`, `sendData`, `sendCommand`) is also available — see [DOCUMENTATION.md](DOCUMENTATION.md).

### 4. Bridging ESP-NOW + Arduino WiFi UDP on an ESP32 Hub

To let Arduino UNO R4 WiFi / Pico W nodes talk to the same Hub as ESP-NOW battery sensors:

```cpp
#define APN_NO_PLATFORM_TRANSPORT
#include <AutoPairingNetwork.h>
#include <platform/TransportEsp32.h>
#include <platform/TransportArduinoUdp.h>

apn::TransportEsp32 espNow;
apn::TransportArduinoUdp udp;
apn::DualTransport bridge(&espNow, &udp);
apn::StorageEsp32 storage;
apn::Engine hub;

void setup() {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin("YOUR_SSID", "YOUR_PASS");
    while (WiFi.status() != WL_CONNECTED) delay(250);

    apn::Config cfg;
    cfg.role = apn::ROLE_HUB;
    cfg.nodeId = APN_HUB_NODE_ID;
    cfg.channel = WiFi.channel();
    cfg.setNetworkName("home-sensors");
    cfg.setNodeName("bridge-hub");

    hub.begin(cfg, &bridge, &storage);
}
```

### 5. Custom Transport ("and more": LoRa / nRF24 / Serial)

Implement `apn::ITransport` or wire `apn::CallbackTransport`:

```cpp
apn::CallbackTransport radio;
radio.setSendCallback([](void* ctx, const uint8_t dst[6], const uint8_t* data, size_t len) -> bool {
    // Send frame over LoRa / nRF24 / RS-485
    return true;
});
radio.setPollCallback([](void* ctx, apn::CallbackTransport* self) {
    // When a frame arrives, call self->pushIncoming(srcMac, buf, len, rssi);
});
net.beginNode("my-net", "lora-node", &radio);
```

---

## Configuration Macros

Define any of these before `#include <AutoPairingNetwork.h>` (or via `-D` build flags in `platformio.ini`):

| Macro | Default | Description |
| :--- | :---: | :--- |
| `APN_MAX_NODES` | `24` | Max nodes tracked in Hub registry |
| `APN_MAILBOX_SIZE` | `12` | Max queued commands for sleeping nodes |
| `APN_MAX_CMD_QUEUE_PAYLOAD` | `64` | Max payload bytes per queued Mailbox command |
| `APN_UPLINK_QUEUE_SIZE` | `24` (ESP32) / `12` (ESP8266) / `8` | Gateway uplink buffer depth for Database / Home Assistant uploads |
| `APN_UPLINK_PAYLOAD_MAX` | `128` (ESP32) / `96` | Max payload bytes stored per buffered uplink packet |
| `APN_RX_QUEUE_SIZE` | `8` | ISR/WiFi-task receive ring buffer depth |
| `APN_DEFAULT_UDP_PORT` | `4210` | Default UDP port for `TransportArduinoUdp` |
| `APN_FORCE_UDP_TRANSPORT` | unset | Force WiFi UDP instead of ESP-NOW on ESP32/ESP8266 |

---

## Examples Included

- **Ultra-Easy Quickstarts (~10 lines each)**:
  - `00_Easy_SleepySensor` — Fluent `net.reading()...sendAndSleep(60)` deep-sleep sensor.
  - `00_Easy_OledOrRelayNode` — 1-line `bindPin`, `onSwitch`, `onText` remote OLED/relay node.
  - `00_Easy_WiFiGateway` — 1-line `startGateway` + Home Assistant Webhook / REST DB / InfluxDB / `onJson`.
- **Full & Advanced Examples**:
  1. `01_HubDataCollector` — Central Hub collecting telemetry and sending Serial commands (`on`, `off`, `sleep`, `list`).
  2. `02_DeepSleepSensorNode` — Deep-sleep battery sensor with RTC fast wake, Hub Mailbox commands, and `preventSleep()`.
  3. `03_OledDisplayNode` — Always-on node toggling an OLED display ON/OFF from remote commands.
  4. `04_SensorWithButtonToOled` — Sensor node that also toggles another node's OLED on button press.
  5. `05_ArduinoWifiUdpNode` — Running `AutoPairingNetwork` over WiFi UDP on Arduino UNO R4 WiFi / Nano 33 IoT / Pico W.
  6. `06_HomeAssistantMqttGateway` — WiFi + ESP-NOW Hub with Home Assistant MQTT Auto-Discovery and bidirectional OLED switch control.
  7. `07_DatabaseHttpBatchGateway` — WiFi + ESP-NOW Hub buffering sensor packets in `UplinkQueue` (with ESP32 FreeRTOS background pumping) and batch-uploading JSON / InfluxDB Line Protocol.

## License

MIT License — see [LICENSE](LICENSE).
