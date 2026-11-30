# AutoPairingNetwork — Complete Documentation & Examples

> **Zero-configuration, deep-sleep-friendly ESP-NOW & WiFi UDP networking library for ESP32, ESP8266, Arduino WiFi boards, and custom radios.**  
> Compatible with **Arduino IDE (1.8.x & 2.x)** and **PlatformIO**.

---

## Table of Contents

1. [Overview & Architecture](#1-overview--architecture)
2. [Supported Hardware & Transports](#2-supported-hardware--transports)
3. [Installation & Project Setup](#3-installation--project-setup)
4. [Core Concepts & Workflows](#4-core-concepts--workflows)
   - [Zero-Config Auto-Pairing & Channel Discovery](#41-zero-config-auto-pairing--channel-discovery)
   - [Deep-Sleep Lifecycle & RTC Fast Wake](#42-deep-sleep-lifecycle--rtc-fast-wake)
   - [Remote Node Control & The Hub Mailbox](#43-remote-node-control--the-hub-mailbox)
   - [Node-to-Node Commands](#44-node-to-node-commands)
   - [ESP-NOW Hardware Encryption](#45-esp-now-hardware-encryption)
   - [Normal WiFi Coexistence, Databases & Home Assistant](#46-normal-wifi-coexistence-databases--home-assistant)
5. [Complete API Reference](#5-complete-api-reference)
   - [Compile-Time Configuration Macros](#51-compile-time-configuration-macros)
   - [Enums](#52-enums)
   - [Data Structures](#53-data-structures)
   - [Utility Functions](#54-utility-functions)
   - [`AutoPairingNetwork` (`apn::Network` & `apn::Engine`) Methods](#55-autopairingnetwork-apnnetwork--apnengine-methods)
   - [Telemetry, Database & Home Assistant API (`AutoPairingTelemetry.h`)](#56-telemetry-database--home-assistant-api-autopairingtelemetryh)
   - [Transport & Storage Interfaces](#57-transport--storage-interfaces)
6. [Wire Protocol Specification](#6-wire-protocol-specification)
7. [Complete Annotated Examples](#7-complete-annotated-examples)
   - [Example 1: Central Hub Data Collector + Serial Remote Control](#example-1-central-hub-data-collector--serial-remote-control)
   - [Example 2: Ultra-Low-Power Deep-Sleep Sensor + Queued Mailbox Commands](#example-2-ultra-low-power-deep-sleep-sensor--queued-mailbox-commands)
   - [Example 3: Always-On OLED Display Node (Remote ON/OFF & Text)](#example-3-always-on-oled-display-node-remote-onoff--text)
   - [Example 4: Sensor + Physical Button Toggling Another Node's OLED](#example-4-sensor--physical-button-toggling-another-nodes-oled)
   - [Example 5: Arduino UNO R4 WiFi / Pico W / Nano 33 IoT over WiFi UDP](#example-5-arduino-uno-r4-wifi--pico-w--nano-33-iot-over-wifi-udp)
   - [Example 6: Home Assistant MQTT Auto-Discovery Gateway (`06_HomeAssistantMqttGateway.ino`)](#example-6-home-assistant-mqtt-auto-discovery-gateway)
   - [Example 7: Database HTTP Batch & InfluxDB Gateway (`07_DatabaseHttpBatchGateway.ino`)](#example-7-database-http-batch--influxdb-gateway)
   - [Example 8: ESP32 Dual-Transport Bridge (ESP-NOW + WiFi UDP Hub)](#example-8-esp32-dual-transport-bridge-esp-now--wifi-udp-hub)
   - [Example 9: Custom Radio Transport (`CallbackTransport` for LoRa / nRF24 / Serial)](#example-9-custom-radio-transport-callbacktransport-for-lora--nrf24--serial)
8. [Best Practices & Troubleshooting](#8-best-practices--troubleshooting)

---

## 1. Overview & Architecture

> **Just want the shortest possible code?** Jump straight to [Ultra-Easy High-Level API](#551-ultra-easy-high-level-api-zero-boilerplate) or open `examples/00_Easy_SleepySensor`, `00_Easy_OledOrRelayNode`, and `00_Easy_WiFiGateway` (~10 lines each!).

Standard ESP-NOW sketches typically require hardcoding 6-byte peer MAC addresses, matching WiFi channels manually, dealing with ESP32's 20-peer hardware table ceiling, and figuring out how to talk to battery nodes that spend 99.9% of their time in deep sleep.

**`AutoPairingNetwork`** solves these challenges with a single star-and-peer architecture built around three roles:

| Role | Starter Method | Typical Hardware | Purpose |
| :--- | :--- | :--- | :--- |
| **`ROLE_HUB`** | `beginHub(...)` | Always-on ESP32 / ESP8266 / Arduino WiFi | Collects telemetry from all nodes, answers pairing requests, manages node registry & Mailbox, routes commands |
| **`ROLE_NODE`** | `beginNode(...)` | Always-on actuator / display / sensor | Auto-pairs with Hub, sends telemetry, stays awake in `loop()` to execute instant remote commands (e.g. OLED ON/OFF, relay) |
| **`ROLE_SLEEPY_NODE`** | `beginSleepyNode(...)` | Battery-powered ESP32 / ESP8266 | Restores pairing from RTC memory in <1 ms, wakes → sends data → receives queued Mailbox commands → sleeps |

### Network Topology

```mermaid
flowchart LR
    S1["Sleepy Sensor 1<br/>(ESP32 Battery)<br/>RTC Fast Wake"] -->|DATA + ACK / Mailbox CMD| HUB["Central Hub<br/>(ROLE_HUB)<br/>Node Registry + Mailbox"]
    S2["Sleepy Sensor 2<br/>(ESP8266 Battery)"] -->|DATA + ACK / Mailbox CMD| HUB
    BTN["Desk Switch / Sensor<br/>(ROLE_NODE)"] -->|DATA & Routed CMD| HUB
    HUB -->|Instant CMD_OLED_POWER| OLED["OLED Display Node<br/>(ROLE_NODE: 'oled-panel')"]
    UNO["Arduino UNO R4 WiFi / Pico W<br/>(TransportArduinoUdp)"] -.->|WiFi UDP / DualTransport| HUB
```

### Key Reliability Guarantees

- **Zero dynamic heap allocations (`new`/`malloc`)** in the core protocol engine (`apn::Engine`), making it safe for long-running microcontroller deployments.
- **ISR / WiFi-Task Safe**: Hardware receive callbacks on ESP32 and ESP8266 only copy frames into a fixed-size ring buffer (`APN_RX_QUEUE_SIZE = 8`); all parsing, NVS writes, user callbacks, and replies run safely on the main Arduino thread inside `update()`.
- **Alignment & Endianness Safe**: All wire headers and control payloads use explicit little-endian byte serialization, preventing unaligned memory traps on ARM Cortex-M0+ (SAMD21) and Xtensa MCUs.
- **Duplicate Delivery Suppression**: Retried `DATA` and `CMD` frames are automatically ACKed again without re-triggering your `onData` or `onCommand` callbacks a second time.
- **LRU Hardware Peer Eviction**: On ESP32 and ESP8266, `TransportEsp32` and `TransportEsp8266` automatically manage up to 16 active unicast hardware peer slots using LRU eviction, allowing a single Hub to collect from 30+ sensors (`#define APN_MAX_NODES 40`) without hitting `ESP_ERR_ESPNOW_FULL`.

---

## 2. Supported Hardware & Transports

`AutoPairingNetwork` automatically selects the best native transport for your target board when you include `<AutoPairingNetwork.h>`:

| Board / Platform | Auto-Selected Transport | Storage Backend | Deep Sleep Support |
| :--- | :--- | :--- | :--- |
| **ESP32 / S2 / S3 / C3 / C6** (Arduino-ESP32 v2.x, v3.0–3.2, v3.3+ / IDF 4.x, 5.0–5.4, 5.5+) | `apn::TransportEsp32` (Native ESP-NOW) | `apn::StorageEsp32` (`RTC_DATA_ATTR` + `Preferences` NVS) | Native `esp_deep_sleep_start()` |
| **ESP8266** (Wemos D1 Mini, NodeMCU, ESP-12F) | `apn::TransportEsp8266` (Native ESP-NOW) | `apn::StorageEsp8266` (`ESP.rtcUserMemory` + `EEPROM`) | Native `ESP.deepSleep()` |
| **Arduino UNO R4 WiFi** (`WiFiS3.h`) | `apn::TransportArduinoUdp` (WiFi UDP) | `apn::StorageArduinoUdp` (RAM + `EEPROM`) | Fallback delay / custom sleep |
| **Arduino Nano 33 IoT / MKR WiFi 1010** (`WiFiNINA.h`) | `apn::TransportArduinoUdp` (WiFi UDP) | `apn::StorageArduinoUdp` (RAM) | Fallback delay / custom sleep |
| **Arduino MKR1000** (`WiFi101.h`) | `apn::TransportArduinoUdp` (WiFi UDP) | `apn::StorageArduinoUdp` (RAM) | Fallback delay / custom sleep |
| **Raspberry Pi Pico W (RP2040)**, **Portenta H7**, **GIGA R1 WiFi** (`WiFi.h`) | `apn::TransportArduinoUdp` (WiFi UDP) | `apn::StorageArduinoUdp` (RAM + `EEPROM` if available) | Fallback delay / custom sleep |
| **ESP32 / ESP8266 in LAN UDP Mode** | Define `#define APN_FORCE_UDP_TRANSPORT` before `#include <AutoPairingNetwork.h>` | `apn::StorageArduinoUdp` | Native ESP sleep |
| **LoRa, nRF24L01, HC-12, RS-485, UART, CAN** | Custom `apn::ITransport` or `apn::CallbackTransport` | `apn::MemoryStorage` or custom `apn::IStorage` | Platform HAL |

> **ESP-IDF Version Compatibility**: `TransportEsp32` automatically adapts to Espressif's breaking ESP-NOW callback signature changes across ESP-IDF `<5.0`, `5.0–5.4` (`esp_now_recv_info_t`), and `>=5.5` (`wifi_tx_info_t`).

---

## 3. Installation & Project Setup

### Arduino IDE (1.8.x and 2.x)

1. Download or clone the library folder into your Arduino sketchbook `libraries` folder:
   - Windows: `Documents\Arduino\libraries\AutoPairingNetwork\`
   - macOS: `~/Documents/Arduino/libraries/AutoPairingNetwork/`
   - Linux: `~/Arduino/libraries/AutoPairingNetwork/`
   *(Alternatively, zip the repository and select **Sketch → Include Library → Add .ZIP Library...**)*
2. Restart Arduino IDE.
3. Open ready-to-run sketches via **File → Examples → AutoPairingNetwork**.
4. Include the library in any sketch:
   ```cpp
   #include <AutoPairingNetwork.h>
   ```

### PlatformIO

Add the library to your `platformio.ini` via local path or Git URL:

```ini
; Example: ESP32 Hub or Sensor
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
lib_deps =
    file://D:/Projects/auto_pairing_network
build_flags =
    -DAPN_MAX_NODES=32
    -DAPN_MAILBOX_SIZE=16

; Example: ESP8266 Sensor
[env:d1_mini]
platform = espressif8266
board = d1_mini
framework = arduino
monitor_speed = 115200
lib_deps =
    file://D:/Projects/auto_pairing_network

; Example: Arduino UNO R4 WiFi (WiFi UDP transport)
[env:uno_r4_wifi]
platform = renesas-ra
board = uno_r4_wifi
framework = arduino
monitor_speed = 115200
lib_deps =
    file://D:/Projects/auto_pairing_network
```

---

## 4. Core Concepts & Workflows

### 4.1 Zero-Config Auto-Pairing & Channel Discovery

1. The Hub starts on a WiFi channel (e.g. channel `6`, or automatically locks to your router's channel if connected to WiFi) and hashes your `networkName` (e.g. `"home-sensors"`) into a 16-bit `networkId`.
2. When a node boots for the first time without saved pairing data, it derives a deterministic 16-bit `nodeId` from its MAC address (avoiding `0`, `1`, and `0xFFFF`), then sweeps channels `minChannel..maxChannel` (`1..13`), broadcasting `PAIR_REQ` frames containing its `role`, `capabilities`, `wakeIntervalMs`, and `nodeName`.
3. Only a Hub matching the exact `networkId` responds with a unicast `PAIR_RESP` containing its active `channel`, confirmed/collision-resolved `assignedNodeId`, `hubName`, and pending Mailbox count.
4. The node immediately stops scanning, registers the Hub as an ESP-NOW peer, saves the pairing record to **RTC memory** and (when `persistToFlash == true`) **NVS/EEPROM Flash**, and fires `onNodePaired`.

**Automatic Channel Migration Recovery**: If the Hub restarts on a different WiFi channel (for instance, your WiFi router switched from channel 6 to channel 11), sleepy nodes increment `consecutiveFailures` in RTC memory. Once `consecutiveFailures >= config.rePairAfterFailures` (default `2`) and `autoRePairOnSendFail == true`, the node automatically scans channels, rediscovers the Hub on channel 11, saves the new channel, and delivers its reading without data loss.

### 4.2 Deep-Sleep Lifecycle & RTC Fast Wake

```mermaid
sequenceDiagram
    participant Node as Sleepy Node (ESP32/ESP8266)
    participant RTC as RTC Memory (CRC-32)
    participant Hub as Central Hub

    Note over Node: Wake from Deep Sleep
    Node->>RTC: Load PersistedPairingState (<1 ms)
    RTC-->>Node: Valid hubMac, channel=6, nodeId, seq
    Note over Node: Zero channel scan! Lock directly to ch 6
    Node->>Hub: PKT_DATA (sensor struct, FLAG_ACK_REQUESTED | FLAG_SLEEPY_NODE)
    Hub->>Hub: Fire onData() & check Mailbox
    alt No queued commands
        Hub-->>Node: PKT_DATA_ACK (FLAG_HAS_PENDING_CMD = 0)
        Node->>RTC: Save updated txSeq
        Note over Node: deepSleep(intervalMs) immediately (~10 ms awake!)
    else Command(s) queued in Mailbox
        Hub-->>Node: PKT_DATA_ACK (FLAG_HAS_PENDING_CMD = 1)
        Hub->>Node: PKT_CMD (FLAG_WAS_QUEUED)
        Node->>Node: Fire onCommand() (e.g. update interval or preventSleep())
        Node-->>Hub: PKT_CMD_ACK
        Hub->>Hub: Remove delivered command from Mailbox
        Note over Node: deepSleep() (or stay awake if preventSleep() called)
    end
```

- **`checkInbox()`**: If a sleepy node wakes on an external button/timer and wants to check for queued commands *without* sending telemetry, call `net.checkInbox()`. It sends a lightweight 0-byte `PKT_POLL` and drains any queued Mailbox commands.
- **`preventSleep()` / `allowSleep()`**: If a remote command tells a battery node to keep a local OLED screen or status LED active, call `net.preventSleep()` inside `onCommand(...)`. Subsequent calls to `net.deepSleep(...)` immediately return `false` so `loop()` runs normally until another command (or a timeout) calls `net.allowSleep()`.

### 4.3 Remote Node Control & The Hub Mailbox

When you call `net.sendCommand(target, cmdId, payload)` on the Hub:

1. **Always-On Node (`!node.sleepy`)**: The Hub sends `PKT_CMD` immediately and waits for `PKT_CMD_ACK`.
   - If ACKed → returns `apn::DELIVERED_NOW`.
   - If unreachable (e.g. temporarily unplugged) and `queueIfAsleep == true` → automatically queues into the Hub Mailbox and returns `apn::QUEUED_FOR_WAKE`.
2. **Sleepy Node (`node.sleepy`) or Not-Yet-Paired Node ID**:
   - Directly queues into the Hub Mailbox (zero blocking radio timeout!) and returns `apn::QUEUED_FOR_WAKE`.
3. **Smart Command Coalescing**:
   - If you send `CMD_OLED_POWER = 1`, then `0`, then `1` while a node is sleeping, the Mailbox **overwrites** the existing queued entry for `(targetNodeId, commandId)` in-place so the node receives the latest desired state and doesn't waste queue slots.
   - Distinct `commandId`s (e.g. `CMD_OLED_POWER` and `CMD_SET_INTERVAL`) queue side-by-side and drain in FIFO order when the node wakes.

### 4.4 Node-to-Node Commands

A non-Hub node (such as a wireless wall button or desk sensor) can control another node directly by ID or name:

```cpp
uint8_t on = 1;
net.sendCommand("oled-panel", CMD_OLED_POWER, on);
```

Under the hood:
1. If `"oled-panel"` is not yet in the node's local `PeerCache`, the node queries the Hub via `PKT_PEER_REQ` / `PKT_PEER_RESP`.
2. If the target node is always-on and directly reachable on the same channel, the node attempts direct unicast first (`DELIVERED_NOW`).
3. Otherwise (or if the target is a sleeping node), the node sends `PKT_CMD` to the Hub with `FLAG_ROUTED_VIA_HUB`. The Hub preserves the original `srcId`, forwards it immediately to always-on targets or queues it in the Mailbox for sleeping targets, and returns the exact `DeliveryStatus` back to the sender!

### 4.5 ESP-NOW Hardware Encryption

On ESP32 and ESP8266, you can enable ESP-NOW AES-128 CCMP encryption for unicast frames using `apn::Config`:

```cpp
apn::Config cfg;
cfg.role = apn::ROLE_NODE;
cfg.setNetworkName("secure-home");
cfg.setNodeName("door-sensor");
cfg.useEncryption = true;
memcpy(cfg.pmk, "0123456789ABCDEF", 16);  // 16-byte Primary Master Key (must match on all nodes)
memcpy(cfg.lmk, "FEDCBA9876543210", 16);  // 16-byte Local Master Key (must match on Hub & nodes)
net.begin(cfg);
```

> **Note**: Per Espressif hardware rules, ESP-NOW broadcast frames (`FF:FF:FF:FF:FF:FF`, used for `PAIR_REQ` discovery) cannot be encrypted at the MAC layer and are always sent unencrypted. Once paired, all unicast `DATA`, `CMD`, `POLL`, and `ACK` frames use LMK encryption. Remember ESP32 hardware limits simultaneous encrypted peers (typically 6–17 depending on IDF config), which `TransportEsp32`'s LRU peer manager handles transparently.

### 4.6 Normal WiFi Coexistence, Databases & Home Assistant

Running ESP-NOW simultaneously with normal Station WiFi (`WIFI_STA` / `WIFI_AP_STA`) to push data to Home Assistant, MQTT, InfluxDB, Supabase, or PostgreSQL has four classic embedded pitfalls—all handled automatically by `beginGatewayHub()` + `connectWiFi()`:

1. **WiFi Modem Power Save Dropping Sleepy Sensors**: When connected to an AP, ESP32/ESP8266 turn off their 2.4 GHz receiver between DTIM beacons (`WIFI_PS_MIN_MODEM`), missing 1-ms bursts from waking battery sensors. `AutoPairingNetwork` automatically calls `esp_wifi_set_ps(WIFI_PS_NONE)` (ESP32) and `wifi_set_sleep_type(NONE_SLEEP_T)` (ESP8266) whenever `wifiCoexistence` is enabled.
2. **Router Channel Sync & Roaming (`ESP_ERR_ESPNOW_CHAN`)**: The Hub automatically reads `WiFi.channel()` on startup and tracks channel changes live inside `update()`, binding ESP32 peers with `channel = 0` (follow current STA channel). Meanwhile, nodes scan common WiFi channels **`1, 6, 11` first** (`prioritizeCommonWifiChannels = true`) for 3–4x faster pairing!
3. **Router Outage Channel-Thrashing**: Default `WiFi.setAutoReconnect(true)` scans channels 1..13 endlessly when a router reboots, deafening ESP-NOW. `net.connectWiFi(ssid, pass)` pauses scanning between controlled periodic retry windows (default: 4s scan every 20s) and re-anchors the Hub's ESP-NOW channel so local sensors and OLED switches stay 100% responsive offline while buffering readings in `UplinkQueue`.
4. **Slow HTTPS / TLS / Database / MQTT Blocking ESP-NOW ACKs**: `beginGatewayHub()` enables the zero-allocation **`UplinkQueue`** ring buffer, sends `PKT_DATA_ACK` before user callbacks (`ackBeforeCallback = true`), and on **ESP32 spawns a FreeRTOS background task** (`apn_bg`, protected by a recursive mutex) that pumps `Engine::update()` every 2 ms—even while `loop()` is blocked for 500–1500 ms inside `HTTPClient::POST()` or `WiFiClientSecure`!

---

## 5. Complete API Reference

### 5.1 Compile-Time Configuration Macros

Define any of these **before** `#include <AutoPairingNetwork.h>` (or via `-D` flags in `platformio.ini`):

| Macro | Default | Description |
| :--- | :---: | :--- |
| `APN_MAX_FRAME_SIZE` | `250` | Maximum raw link-layer frame size (ESP-NOW v1 limit is 250 bytes) |
| `APN_HEADER_SIZE` | `15` | Fixed binary protocol header size in bytes |
| `APN_MAX_PAYLOAD_SIZE` | `235` | Maximum user `DATA` payload bytes (`234` bytes for `CMD` payload) |
| `APN_MAX_NODE_NAME_LEN` | `16` | Maximum node name buffer length (15 characters + null terminator) |
| `APN_MAX_NODES` | `24` | Maximum nodes stored in the Hub's `NodeRegistry` |
| `APN_MAILBOX_SIZE` | `12` | Maximum queued commands in the Hub Mailbox |
| `APN_MAX_CMD_QUEUE_PAYLOAD` | `64` | Maximum payload bytes for a queued Mailbox command |
| `APN_UPLINK_QUEUE_SIZE` | `24` (ESP32) / `12` (ESP8266) / `8` | Gateway Hub `UplinkQueue` ring buffer depth (`0` disables buffer) |
| `APN_UPLINK_PAYLOAD_MAX` | `128` (ESP32) / `96` | Maximum payload bytes stored per `UplinkPacket` |
| `APN_MAX_TELEMETRY_METRICS` | `12` | Maximum metrics packed into one `apn::Telemetry` message |
| `APN_PEER_CACHE_SIZE` | `8` | Direct peer cache entries stored on non-Hub nodes |
| `APN_RX_QUEUE_SIZE` | `8` | ISR / WiFi-task receive ring buffer depth |
| `APN_HUB_NODE_ID` | `1` | Default logical ID of the Hub |
| `APN_BROADCAST_NODE_ID` | `0xFFFF` | Broadcast logical target ID |
| `APN_DEFAULT_UDP_PORT` | `4210` | Default UDP port for `TransportArduinoUdp` |
| `APN_DEFAULT_NETWORK_ID` | `0x4150` | Fallback 16-bit network ID if network name is empty |
| `APN_FORCE_UDP_TRANSPORT` | *(unset)* | Force `TransportArduinoUdp` instead of ESP-NOW on ESP32/ESP8266 |
| `APN_NO_UDP_TRANSPORT` | *(unset)* | Disable `TransportArduinoUdp` auto-inclusion |
| `APN_NO_PLATFORM_TRANSPORT` | *(unset)* | Disable all built-in platform transports (for custom radios or desktop tests) |
| `APN_WIFI_HEADER` | *(auto)* | Override WiFi header (e.g. `#define APN_WIFI_HEADER <WiFiNINA.h>`) |
| `APN_UDP_HEADER` | *(auto)* | Override UDP header (e.g. `#define APN_UDP_HEADER <EthernetUdp.h>`) |

### 5.2 Enums

```cpp
namespace apn {

enum NodeRole {
    ROLE_HUB = 0,          // Central data collector & coordinator
    ROLE_NODE = 1,         // Always-on sensor / display / actuator
    ROLE_SLEEPY_NODE = 2   // Deep-sleep battery sensor using RTC + Hub Mailbox
};

enum DeliveryStatus {
    DELIVERED_NOW = 0,           // Delivered & ACKed immediately
    QUEUED_FOR_WAKE = 1,         // Stored in Hub Mailbox for node's next wake
    FAILED_NOT_PAIRED = 2,       // Local node is not paired and pairing failed
    FAILED_UNREACHABLE = 3,      // Target did not ACK and queueing was disabled/unavailable
    FAILED_QUEUE_FULL = 4,       // Hub Mailbox is full (increase APN_MAILBOX_SIZE)
    FAILED_PAYLOAD_TOO_LARGE = 5,// Exceeds 234B (live) or APN_MAX_CMD_QUEUE_PAYLOAD (queued)
    FAILED_TX_ERROR = 6          // Underlying transport send() failed
};

enum NodeCapabilities {
    CAP_NONE = 0x00,
    CAP_ACTUATOR = 0x01,
    CAP_DISPLAY = 0x02,
    CAP_SENSOR = 0x04,
    CAP_ALWAYS_ON = 0x08
};

}
```

### 5.3 Data Structures

#### `apn::Config`

| Field | Type | Default | Description |
| :--- | :--- | :---: | :--- |
| `networkId` | `uint16_t` | `0x4150` | Network isolation ID (use `setNetworkName("...")`) |
| `nodeId` | `uint16_t` | `0` | `0` = auto-assign (`1` on Hub, MAC CRC-16 on Node) |
| `nodeName` | `char[16]` | `""` | Human-readable node name (use `setNodeName("...")`) |
| `role` | `NodeRole` | `ROLE_NODE` | `ROLE_HUB`, `ROLE_NODE`, or `ROLE_SLEEPY_NODE` |
| `capabilities` | `uint8_t` | `CAP_NONE` | Bitmask of `NodeCapabilities` |
| `channel` | `uint8_t` | `1` | Initial WiFi channel (`1..13`; Hub listens on this channel) |
| `minChannel` / `maxChannel` | `uint8_t` | `1` / `13` | Channel scan range during auto-pairing |
| `maxPairPasses` | `uint8_t` | `2` | Full channel sweep passes during `pairNow()` |
| `pairChannelDwellMs` | `uint16_t` | `45` | Listen window per channel during pairing scan (ms) |
| `pairOnBegin` | `bool` | `true` | Automatically run `pairNow()` in `begin()` if unpaired |
| `maxRetries` | `uint8_t` | `3` | Application-level retry count when ACK times out |
| `ackTimeoutMs` | `uint16_t` | `35` | Wait timeout per TX attempt for ACK (ms) |
| `mailboxListenWindowMs` | `uint16_t` | `40` | Extra listen window when Hub signals `FLAG_HAS_PENDING_CMD` |
| `mailboxItemStaleMs` | `uint16_t` | `0` | Expire queued Mailbox commands after N ms (`0` = never expire) |
| `wakeIntervalMs` | `uint32_t` | `0` | Informative wake interval reported to Hub during pairing |
| `autoRePairOnSendFail` | `bool` | `true` | Trigger automatic re-pair scan after repeated delivery failures |
| `rePairAfterFailures` | `uint8_t` | `2` | Consecutive failed `sendData`/`checkInbox` attempts before re-pairing |
| `persistToFlash` | `bool` | `true` | Save pairing state to NVS/EEPROM in addition to RTC memory |
| `wifiCoexistence` | `bool` | `true` | Disable WiFi modem power save & bind ESP32 peers to current STA channel |
| `enableUplinkQueue` | `bool` | `false` | Buffer received Hub `PKT_DATA` packets into `UplinkQueue` (`true` in `beginGatewayHub`) |
| `ackBeforeCallback` | `bool` | `false` | Send `PKT_DATA_ACK` before firing `onData` (`true` in `beginGatewayHub`) |
| `prioritizeCommonWifiChannels` | `bool` | `true` | Scan WiFi channels `1, 6, 11` first during `pairNow()` |
| `useEncryption` | `bool` | `false` | Enable ESP-NOW AES-128 unicast encryption |
| `pmk[16]` / `lmk[16]` | `uint8_t[16]` | all `0` | ESP-NOW Primary & Local Master Keys |

Helper methods on `apn::Config`:
- `void setNetworkName(const char* name)` — hashes string via `fnv1a16()` into `networkId`.
- `void setNodeName(const char* name)` — safely copies up to 15 chars + `\0` into `nodeName`.

#### `apn::PacketInfo`

Passed to `onData` and `onCommand` callbacks:

| Field | Type | Description |
| :--- | :--- | :--- |
| `srcId` | `uint16_t` | Logical node ID of the sender |
| `dstId` | `uint16_t` | Logical node ID of the destination |
| `seq` | `uint16_t` | Packet sequence number |
| `srcMac` | `uint8_t[6]` | Sender MAC address (or `[ip0..3, portHi, portLo]` over UDP) |
| `rssi` | `int8_t` | Signal strength in dBm (ESP32 IDF 5.x+; `0` if unavailable) |
| `isBroadcast` | `bool` | `true` if sent as broadcast |
| `wasQueued` | `bool` | `true` if command was delivered from the Hub Mailbox |
| `isSleepyNode` | `bool` | `true` if sender is registered as a `ROLE_SLEEPY_NODE` |
| `srcName` | `char[16]` | Sender's registered node name (if known) |

#### `apn::NodeInfo`

Stored per node in the Hub's registry (`getNodeByIndex`, `findNodeById`, `findNodeByName`, `onPeerEvent`):

| Field | Type | Description |
| :--- | :--- | :--- |
| `inUse` | `bool` | Whether slot is active |
| `nodeId` | `uint16_t` | Assigned 16-bit node ID |
| `mac` | `uint8_t[6]` | Peer MAC / transport address |
| `name` | `char[16]` | Node name reported during pairing |
| `sleepy` | `bool` | `true` if `ROLE_SLEEPY_NODE` |
| `capabilities` | `uint8_t` | Capability bitmask |
| `lastRssi` | `int8_t` | Last observed RSSI in dBm |
| `wakeIntervalMs` | `uint32_t` | Reported deep-sleep interval (ms) |
| `lastSeenMs` | `uint32_t` | Timestamp (`millis()`) of last packet from this node |

#### `apn::Stats`

Returned by `net.getStats()` (reset with `net.resetStats()`):
- `txPackets`, `rxPackets`, `txRetries`, `txFailures`
- `rxDroppedCrc`, `rxDroppedDup`
- `pairAttempts`, `pairSuccesses`
- `mailboxQueued`, `mailboxDelivered`

### 5.4 Utility Functions

```cpp
// Safely unpack raw payload bytes into a struct or scalar (alignment-safe via memcpy)
template <typename T>
bool apn::unpack(const uint8_t* data, size_t len, T& out);

// Deterministically hash a network name string to a non-zero uint16_t networkId
uint16_t apn::fnv1a16(const char* name);
```

### 5.5 `AutoPairingNetwork` (`apn::Network` & `apn::Engine`) Methods

`AutoPairingNetwork` is a `typedef` for `apn::Network`, which inherits from `apn::Engine`.

#### 5.5.1 Ultra-Easy High-Level API (Zero Boilerplate)

```cpp
// Optional network name (defaults to "apn-default" so single-network setups need zero config)
void setNetwork(const char* networkName);

// 1-line starters
bool startHub(const char* hubName = "hub", uint8_t channel = 1);
bool startGateway(const char* wifiSsid, const char* wifiPass, const char* hubName = "gateway");
bool startNode(const char* nodeName);
bool startSleepy(const char* nodeName, uint32_t defaultSleepSeconds = 60);
bool sleepSeconds(uint32_t defaultSeconds);  // Automatically honors remote setSleepSeconds()

// Fluent telemetry builder (no structs needed!)
net.reading()
   .temperature(22.8f).humidity(48.5f).batteryPct(92)
   .custom("ph", 6.8f).motion(true)
   .send();              // or .sendAndSleep(60) / .sendAndSleepMs(60000)

// 1-line remote control actions (target by "name" OR uint16_t nodeId)
apn::DeliveryStatus turnOn(target);
apn::DeliveryStatus turnOff(target);
apn::DeliveryStatus toggle(target);
apn::DeliveryStatus setSwitch(target, bool on);
apn::DeliveryStatus sendDisplayText(target, const char* text);
apn::DeliveryStatus setValue(target, float value);
apn::DeliveryStatus setPin(target, uint8_t pin, uint8_t level);
apn::DeliveryStatus setSleepSeconds(target, uint32_t seconds);

// 1-line hardware bindings, simple typed callbacks & non-blocking timers
void bindPin(int pin, bool activeLow = false, bool initialOn = false);
void allowRemotePinControl(bool allow = true);
void keepAwakeWhenOn(bool enable = true);
void bindButtonToggle(int buttonPin, const char* targetNodeName, bool activeLow = true);
void onSwitch(void (*cb)(bool on));
void onText(void (*cb)(const char* text));
void onValue(void (*cb)(float value));
void onJson(void (*cb)(const char* json));
void onMetric(void (*cb)(const char* nodeName, const char* key, float value));
bool everyMs(uint32_t intervalMs, uint8_t timerId = 0, bool runFirstImmediately = true);
bool everySeconds(uint32_t seconds, uint8_t timerId = 0, bool runFirstImmediately = true);

// 1-line built-in HTTP/HTTPS Database & Home Assistant uploaders (ESP32 / ESP8266)
void sendToWebhook(const char* url, const char* bearerToken = nullptr, uint32_t flushIntervalMs = 5000);
void sendToInfluxDB(const char* writeUrl, const char* token = nullptr,
                    const char* measurement = "espnow_sensors", uint32_t flushIntervalMs = 5000);
void sendToHomeAssistantWebhook(const char* webhookUrl, uint32_t flushIntervalMs = 2000);

// 2-line Home Assistant MQTT Auto-Discovery bridge (duck-typed for PubSubClient)
apn::HomeAssistantMqtt ha(net);
ha.begin(mqtt, "apn-gateway", "mqtt_user", "mqtt_pass");
ha.update(mqtt);  // call in loop()
```

#### Lifecycle & Initialization (Full Control)

```cpp
// High-level 1-line starters (auto-select platform transport & storage)
bool beginHub(const char* networkName,
              uint8_t channel = 1,
              const char* hubName = "hub",
              apn::ITransport* transport = nullptr,
              apn::IStorage* storage = nullptr);

// Gateway Hub optimized for normal WiFi + Database / Home Assistant
bool beginGatewayHub(const char* networkName,
                     const char* hubName = "gateway-hub",
                     uint8_t fallbackChannel = 1,
                     bool startAsyncTaskOnEsp32 = true,
                     apn::ITransport* transport = nullptr,
                     apn::IStorage* storage = nullptr);

// WiFi coexistence connection manager & ESP32 FreeRTOS background pump
bool connectWiFi(const char* ssid,
                 const char* password,
                 uint32_t initialTimeoutMs = 10000,
                 uint32_t retryIntervalMs = 20000,
                 uint32_t retryWindowMs = 4000);
void maintainWiFi();
bool isWiFiConnected() const;
bool startBackgroundTask(uint32_t intervalMs = 2, int coreId = 0);
void stopBackgroundTask();
bool isBackgroundTaskRunning() const;

bool beginNode(const char* networkName,
               const char* nodeName = nullptr,
               apn::ITransport* transport = nullptr,
               apn::IStorage* storage = nullptr);

bool beginSleepyNode(const char* networkName,
                     const char* nodeName = nullptr,
                     uint32_t wakeIntervalMs = 0,
                     apn::ITransport* transport = nullptr,
                     apn::IStorage* storage = nullptr);

// Advanced starters using full apn::Config
bool begin(const apn::Config& cfg);
bool begin(const apn::Config& cfg, apn::ITransport* transport, apn::IStorage* storage = nullptr);

void end();      // Cleanly stops radio/transport
void update();   // Pumps RX frames & Mailbox retries (call continuously in loop())
```

#### Pairing Control

```cpp
bool pairNow();        // Run channel discovery scan immediately
bool isPaired() const; // True if paired with a Hub (always true on Hub once started)
void clearPairing();   // Wipe RTC + Flash saved pairing state
```

#### Sending Telemetry Data

```cpp
// Raw buffer (up to 235 bytes)
bool sendData(const void* data, size_t len, bool requireAck = true);

// Typed struct or value (compile-time guarded against accidental pointer passing!)
template <typename T>
bool sendData(const T& payload, bool requireAck = true);

// Null-terminated text string
bool sendText(const char* text, bool requireAck = true);

// Self-describing multi-metric telemetry (auto-formats to JSON / InfluxDB / Home Assistant!)
bool sendTelemetry(const apn::Telemetry& telemetry, bool requireAck = true);
```

> Calling `sendData` on a Hub broadcasts the data packet (`APN_BROADCAST_NODE_ID`) to all listening nodes. Calling it on a Node/SleepyNode sends reliably to the Hub (auto-pairing if unpaired, auto-re-pairing on repeated channel failure, and automatically draining any queued Hub Mailbox commands after `DATA_ACK`).

#### Sending Commands (Hub → Node, Hub → Sleepy Node, Node → Node)

```cpp
// Target by 16-bit nodeId (use APN_BROADCAST_NODE_ID for broadcast, APN_HUB_NODE_ID for Hub)
apn::DeliveryStatus sendCommand(uint16_t targetNodeId,
                                uint8_t commandId,
                                const void* payload = nullptr,
                                size_t len = 0,
                                bool queueIfAsleep = true);

template <typename T>
apn::DeliveryStatus sendCommand(uint16_t targetNodeId,
                                uint8_t commandId,
                                const T& payload,
                                bool queueIfAsleep = true);

// Target by nodeName (e.g. "oled-panel" or "bedroom-sensor")
apn::DeliveryStatus sendCommand(const char* targetName,
                                uint8_t commandId,
                                const void* payload = nullptr,
                                size_t len = 0,
                                bool queueIfAsleep = true);

template <typename T>
apn::DeliveryStatus sendCommand(const char* targetName,
                                uint8_t commandId,
                                const T& payload,
                                bool queueIfAsleep = true);
```

#### Deep Sleep & Inbox Control

```cpp
bool checkInbox();               // Poll Hub for queued Mailbox commands without sending telemetry
bool deepSleep(uint32_t durationMs); // Saves state to RTC, stops radio, enters deep sleep; returns false if preventSleep() is active or role is HUB
void preventSleep();             // Prevent deepSleep() (e.g. while local OLED is turned ON)
void allowSleep();               // Re-enable deepSleep()
bool isSleepPrevented() const;
```

#### Callbacks

All callbacks use a zero-allocation `apn::Callback` wrapper supporting plain function pointers, stateless lambdas, and capturing lambdas (up to `4 * sizeof(void*)` captured state):

```cpp
void onData(void (*cb)(const apn::PacketInfo& info, const uint8_t* data, size_t len));
void onCommand(void (*cb)(const apn::PacketInfo& info, uint8_t commandId, const uint8_t* payload, size_t len));
void onNodePaired(void (*cb)(uint16_t nodeId, const uint8_t hubMac[6], uint8_t channel));
void onPeerEvent(void (*cb)(const apn::NodeInfo& node));  // Hub: fired when a node pairs
```

#### Hub Registry, Mailbox & Diagnostics

```cpp
size_t nodeCount() const;
const apn::NodeInfo* getNodeByIndex(size_t index) const;
const apn::NodeInfo* findNodeById(uint16_t nodeId) const;
const apn::NodeInfo* findNodeByName(const char* name) const;

size_t pendingMailboxCount(uint16_t targetNodeId = 0) const; // 0 = total across all nodes
void clearMailboxFor(uint16_t targetNodeId);                 // 0 = clear entire mailbox

// Gateway UplinkQueue & Home Assistant discovery tracking
void setUplinkQueueEnabled(bool enabled);
bool isUplinkQueueEnabled() const;
size_t uplinkCount() const;
bool peekUplink(apn::UplinkPacket& out) const;
bool popUplink(apn::UplinkPacket& out);
bool dropUplink();
void clearUplink();
bool isHaMetricDiscovered(uint16_t nodeId, uint8_t metricBit) const;
void markHaMetricDiscovered(uint16_t nodeId, uint8_t metricBit);

uint16_t getNodeId() const;
uint8_t getChannel() const;
apn::NodeRole getRole() const;
void getLocalMac(uint8_t outMac[6]) const;
void getHubMac(uint8_t outMac[6]) const;
const apn::Config& getConfig() const;
const apn::Stats& getStats() const;
void resetStats();
```

### 5.6 Telemetry, Database & Home Assistant API (`AutoPairingTelemetry.h`)

#### Building Self-Describing Telemetry on Sensor Nodes

```cpp
apn::Telemetry t;
t.addTemperature(22.8f);         // -> "temperature" (°C, HA device_class: temperature)
t.addHumidity(48.5f);            // -> "humidity" (%, HA device_class: humidity)
t.addPressureHpa(1013.2f);       // -> "pressure" (hPa)
t.addBatteryMv(3980);            // -> "battery_mv" (mV)
t.addBatteryPct(86);             // -> "battery" (%)
t.addLux(320.5f);                // -> "illuminance" (lx)
t.addCo2Ppm(640);                // -> "co2" (ppm)
t.addVoltage(12.4f);             // -> "voltage" (V)
t.addCurrentMa(150.0f);          // -> "current" (mA)
t.addPowerW(1.86f);              // -> "power" (W)
t.addDistanceCm(42.3f);          // -> "distance" (cm)
t.addMoisturePct(61.0f);         // -> "moisture" (%)
t.addDoor(false);                // -> binary_sensor "door" ("ON"/"OFF")
t.addMotion(true);               // -> binary_sensor "motion" ("ON"/"OFF")
t.addSwitchState(true);          // -> binary_sensor "switch_state" ("ON"/"OFF")
t.addCustomFloat("ph", 6.8f);    // Custom named float/int/bool metrics
t.addCustomInt("pulses", 120);
t.addCustomBool("pump", false);

net.sendTelemetry(t);
```

#### Exporting on the Gateway Hub (Zero Heap / Zero External Libraries)

```cpp
// Parse self-describing telemetry into metrics[]
apn::TelemetryView tv;
bool ok = apn::parseTelemetry(pkt.payload, pkt.payloadLen, tv);

// Single JSON object (works for Telemetry metrics OR custom structs via "raw_hex")
size_t len = apn::formatJson(buf, sizeof(buf), pkt);

// Batched JSON array `[ {...}, {...} ]` draining UplinkQueue safely without truncation
size_t count = 0;
size_t batchLen = apn::formatJsonBatch(buf, sizeof(buf), net, 10, &count);

// InfluxDB v1/v2 Line Protocol
size_t lineLen = apn::formatInfluxLine(buf, sizeof(buf), "espnow_sensors", pkt);

// Home Assistant MQTT Auto-Discovery topics & config JSON
apn::ha::buildStateTopic(topic, sizeof(topic), "apn", pkt.nodeId);
apn::ha::buildCommandTopic(cmdTopic, sizeof(cmdTopic), "apn", pkt.nodeId, "oled");
apn::ha::buildDiscoveryTopic(cfgTopic, sizeof(cfgTopic), "homeassistant", metric, pkt.nodeId);
apn::ha::buildSensorDiscoveryJson(cfgJson, sizeof(cfgJson), "apn", pkt.nodeId, pkt.nodeName, metric);
apn::ha::buildSwitchDiscoveryJson(swJson, sizeof(swJson), "homeassistant", "apn",
                                  pkt.nodeId, pkt.nodeName, "oled", "OLED Display",
                                  swTopic, sizeof(swTopic));
```

### 5.7 Transport & Storage Interfaces

- **`apn::ITransport`** (`src/AutoPairingTransport.h`): Implement `begin`, `end`, `setChannel`, `getChannel`, `getLocalMac`, `addPeer`, `send`, and `poll` (calling `deliverRx(...)` on incoming packets) to support any radio or bus.
- **`apn::CallbackTransport`**: Zero-boilerplate wrapper around `ITransport` using C callbacks (`setSendCallback`, `setPollCallback`, `pushIncoming`, `setLocalMac`, etc.).
- **`apn::DualTransport`**: Combines two `ITransport*` objects behind one `Engine` (tracks which peer MAC came from the secondary transport and forwards broadcasts to both).
- **`apn::IStorage`** (`src/AutoPairingStorage.h`): Implement `loadRtc`, `saveRtc`, `clearRtc` (and optional `loadFlash`, `saveFlash`, `clearFlash`) to customize persistence (e.g. external FRAM or LittleFS).

---

## 6. Wire Protocol Specification

Every over-the-air frame fits strictly inside the **250-byte ESP-NOW v1 frame limit** (`15-byte header + 0..235-byte payload`). All multi-byte integers are **little-endian**.

| Byte Offset | Size | Field | Description |
| :---: | :---: | :--- | :--- |
| `0` | 1 | `magic` | Fixed `0xA9` |
| `1` | 1 | `version` | Protocol version `0x01` |
| `2..3` | 2 | `networkId` | 16-bit network hash (`fnv1a16`) |
| `4` | 1 | `type` | Packet type (see table below) |
| `5` | 1 | `flags` | Bitmask (`ACK_REQUESTED`, `SLEEPY_NODE`, `HAS_PENDING_CMD`, `ROUTED_VIA_HUB`, `IS_BROADCAST`, `WAS_QUEUED`) |
| `6..7` | 2 | `srcId` | Originator logical node ID |
| `8..9` | 2 | `dstId` | Destination logical node ID (`0x0001` Hub, `0xFFFF` Broadcast) |
| `10..11` | 2 | `seq` | Sequence number (1..65535, wraps skipping 0) |
| `12` | 1 | `payloadLen` | Payload length `0..235` |
| `13..14` | 2 | `crc16` | CRC-16-CCITT (`0x1021`, init `0xFFFF`) over bytes `0..12` + payload |
| `15..N` | `payloadLen` | `payload` | Application or control payload |

### Packet Types

| Type | Hex | Payload Layout |
| :--- | :---: | :--- |
| `PKT_PAIR_REQ` | `0x01` | `[role:1B][capabilities:1B][wakeIntervalMs:4B LE][nodeName:16B]` (22 B) |
| `PKT_PAIR_RESP` | `0x02` | `[channel:1B][assignedNodeId:2B LE][pendingCmdCount:1B][hubName:16B]` (20 B) |
| `PKT_DATA` | `0x10` | User binary/struct/text payload (`0..235` B) |
| `PKT_DATA_ACK` | `0x11` | Empty (`0` B); `FLAG_HAS_PENDING_CMD` signals queued Mailbox commands |
| `PKT_CMD` | `0x20` | `[commandId:1B][cmdPayload:0..234B]` |
| `PKT_CMD_ACK` | `0x21` | `[commandId:1B][DeliveryStatus:1B]` (2 B) |
| `PKT_POLL` | `0x30` | Empty (`0` B) |
| `PKT_POLL_RESP` | `0x31` | `[pendingCmdCount:1B]` (1 B) |
| `PKT_PEER_REQ` | `0x40` | `[targetNodeId:2B LE][targetName:16B]` (18 B) |
| `PKT_PEER_RESP` | `0x41` | `[found:1B][sleepy:1B][nodeId:2B LE][mac:6B]` (10 B) |

---

## 7. Complete Annotated Examples

All `.ino` examples are included in the `examples/` directory ready to open in Arduino IDE or PlatformIO. Start with the **3 Ultra-Easy Quickstarts** below (~10 lines each), or scroll down for full custom-struct / low-level examples.

---

### Example 0A: Ultra-Easy Deep-Sleep Battery Sensor (`00_Easy_SleepySensor.ino`)

```cpp
#include <AutoPairingNetwork.h>

AutoPairingNetwork net;

void setup() {
    net.startSleepy("bedroom");

    // Replace constants with your real sensor reads (BME280, DHT22, ADC...)
    net.reading()
        .temperature(22.8f)
        .humidity(48.5f)
        .batteryPct(92)
        .sendAndSleep(60);  // Auto-pairs, sends, checks queued commands, deep-sleeps 60s!
}

void loop() {
    net.update();
}
```

### Example 0B: Ultra-Easy Remote OLED / Relay Node (`00_Easy_OledOrRelayNode.ino`)

```cpp
#include <AutoPairingNetwork.h>

AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);
#ifdef LED_BUILTIN
    net.bindPin(LED_BUILTIN);  // Auto-drives GPIO on turnOn/turnOff/toggle!
#endif
    net.onSwitch([](bool on) {
        Serial.println(on ? F("[OLED] ON") : F("[OLED] OFF"));
        // display.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
    });
    net.onText([](const char* text) {
        Serial.print(F("[OLED TEXT] "));
        Serial.println(text);
    });
    net.startNode("oled");
}

void loop() {
    net.update();
}
```

### Example 0C: Ultra-Easy WiFi Gateway → Home Assistant / Database (`00_Easy_WiFiGateway.ino`)

```cpp
#include <AutoPairingNetwork.h>

AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);
    net.startGateway("YOUR_WIFI_SSID", "YOUR_WIFI_PASSWORD");

    // Option A: Print ready-made JSON to Serial
    net.onJson([](const char* json) { Serial.println(json); });

    // Option B: Home Assistant Built-in Webhook (ZERO MQTT broker needed!)
    // net.sendToHomeAssistantWebhook("http://homeassistant.local:8123/api/webhook/my_espnow_hook");

    // Option C: REST API / Supabase / Node-RED (batched JSON array)
    // net.sendToWebhook("http://192.168.1.50:3000/api/readings", "optional-bearer-token");

    // Option D: InfluxDB v2 Line Protocol
    // net.sendToInfluxDB("http://192.168.1.50:8086/api/v2/write?org=home&bucket=iot", "my-token");
}

void loop() {
    net.update();
    // if (net.everySeconds(30)) net.toggle("oled");
}
```

---

### Example 1: Central Hub Data Collector + Serial Remote Control

**File**: `examples/01_HubDataCollector/01_HubDataCollector.ino`  
**Use case**: One central ESP32/ESP8266 Hub receives sensor readings from all nodes and lets you type `on`, `off`, `sleep`, or `list` in the Serial Monitor to control remote displays and sleepy sensors.

```cpp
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
```

---

### Example 2: Ultra-Low-Power Deep-Sleep Sensor + Queued Mailbox Commands

**File**: `examples/02_DeepSleepSensorNode/02_DeepSleepSensorNode.ino`  
**Use case**: Battery-powered ESP32/ESP8266 that pairs once, restores from RTC memory on every subsequent wake without scanning, sends telemetry, applies any queued commands from the Hub Mailbox, and sleeps again (unless `CMD_OLED_POWER = 1` keeps it awake via `preventSleep()`).

```cpp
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

// Persist user sleep interval across ESP32 deep sleep in RTC memory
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
```

---

### Example 3: Always-On OLED Display Node (Remote ON/OFF & Text)

**File**: `examples/03_OledDisplayNode/03_OledDisplayNode.ino`  
**Use case**: Always-on display node named `"oled-panel"` that immediately reacts to `CMD_OLED_POWER` and `CMD_OLED_TEXT` from the Hub or any other node. Works out of the box via `LED_BUILTIN` + Serial, or uncomment `#define USE_ADAFRUIT_SSD1306` for a real I2C SSD1306 OLED.

```cpp
#include <AutoPairingNetwork.h>

// #define USE_ADAFRUIT_SSD1306
#ifdef USE_ADAFRUIT_SSD1306
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
Adafruit_SSD1306 display(128, 64, &Wire, -1);
#endif

enum AppCommand : uint8_t {
    CMD_OLED_POWER = 1,
    CMD_OLED_TEXT = 2
};

AutoPairingNetwork net;
bool g_oledOn = true;
char g_lastText[64] = "Waiting for data...";

void applyOledState() {
#ifdef LED_BUILTIN
    digitalWrite(LED_BUILTIN, g_oledOn ? HIGH : LOW);
#endif
    Serial.print(F("[OLED] Power="));
    Serial.print(g_oledOn ? F("ON") : F("OFF"));
    Serial.print(F(" Text=\""));
    Serial.print(g_lastText);
    Serial.println(F("\""));

#ifdef USE_ADAFRUIT_SSD1306
    display.ssd1306_command(g_oledOn ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
    if (g_oledOn) {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);
        display.println(g_lastText);
        display.display();
    }
#endif
}

void setup() {
    Serial.begin(115200);
    delay(300);

#ifdef LED_BUILTIN
    pinMode(LED_BUILTIN, OUTPUT);
#endif
#ifdef USE_ADAFRUIT_SSD1306
    display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
#endif

    net.onCommand([](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        Serial.print(F("Remote command "));
        Serial.print(cmdId);
        Serial.print(F(" from node ID="));
        Serial.println(info.srcId);

        if (cmdId == CMD_OLED_POWER && len >= 1) {
            g_oledOn = (payload[0] != 0);
            applyOledState();
        } else if (cmdId == CMD_OLED_TEXT && len > 0) {
            size_t copyLen = (len < sizeof(g_lastText) - 1) ? len : (sizeof(g_lastText) - 1);
            memcpy(g_lastText, payload, copyLen);
            g_lastText[copyLen] = '\0';
            g_oledOn = true;
            applyOledState();
        }
    });

    net.onNodePaired([](uint16_t nodeId, const uint8_t hubMac[6], uint8_t ch) {
        (void)hubMac;
        Serial.print(F("Paired as 'oled-panel' ID="));
        Serial.print(nodeId);
        Serial.print(F(" on channel "));
        Serial.println(ch);
    });

    net.beginNode("home-sensors", "oled-panel");
    applyOledState();
}

void loop() {
    net.update();
}
```

---

### Example 4: Sensor + Physical Button Toggling Another Node's OLED

**File**: `examples/04_SensorWithButtonToOled/04_SensorWithButtonToOled.ino`  
**Use case**: A desk node that periodically sends sensor data to the Hub **and** toggles `"oled-panel"` ON/OFF whenever you press its BOOT button.

```cpp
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
```

---

### Example 5: Arduino UNO R4 WiFi / Pico W / Nano 33 IoT over WiFi UDP

**File**: `examples/05_ArduinoWifiUdpNode/05_ArduinoWifiUdpNode.ino`  
**Use case**: Non-Espressif Arduino WiFi boards join the exact same auto-pairing protocol over LAN/SoftAP UDP using `TransportArduinoUdp`.

```cpp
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
```

---

### Example 6: Home Assistant MQTT Auto-Discovery Gateway

**File**: `examples/06_HomeAssistantMqttGateway/06_HomeAssistantMqttGateway.ino`  
**Use case**: WiFi + ESP-NOW Gateway Hub that connects to your home WiFi router (`connectWiFi`), starts `beginGatewayHub()` (disabling WiFi modem sleep + starting the ESP32 FreeRTOS background pump + enabling `UplinkQueue`), automatically registers every sensor metric in **Home Assistant** via MQTT Auto-Discovery, and creates a Home Assistant **Switch** to turn any node's OLED ON/OFF!

```cpp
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
    net.sendCommand(targetNodeId, CMD_OLED_POWER, power);
}

void publishDiscoveryIfNeeded(const apn::UplinkPacket& pkt, const apn::TelemetryView& tv) {
    for (size_t i = 0; i < tv.count; ++i) {
        const apn::DecodedMetric& m = tv.metrics[i];
        uint8_t bit = apn::getStandardMetricMeta(m.type).discoveryBit;
        if (m.type >= apn::METRIC_CUSTOM_FLOAT) {
            bit = static_cast<uint8_t>(16 + (i % 15));
        }
        if (net.isHaMetricDiscovered(pkt.nodeId, bit)) continue;

        char cfgTopic[96];
        char cfgJson[384];
        if (apn::ha::buildDiscoveryTopic(cfgTopic, sizeof(cfgTopic), HA_DISCOVERY_PREFIX, m, pkt.nodeId) > 0 &&
            apn::ha::buildSensorDiscoveryJson(cfgJson, sizeof(cfgJson), MQTT_BASE_PREFIX, pkt.nodeId, pkt.nodeName, m) > 0) {
            publishMqtt(cfgTopic, cfgJson, true);
            net.markHaMetricDiscovered(pkt.nodeId, bit);
        }
    }

    if (!net.isHaMetricDiscovered(pkt.nodeId, 30)) {
        char swTopic[96];
        char swJson[384];
        if (apn::ha::buildSwitchDiscoveryJson(swJson, sizeof(swJson), HA_DISCOVERY_PREFIX,
                                              MQTT_BASE_PREFIX, pkt.nodeId, pkt.nodeName,
                                              "oled", "OLED Display", swTopic, sizeof(swTopic)) > 0) {
            publishMqtt(swTopic, swJson, true);
            net.markHaMetricDiscovered(pkt.nodeId, 30);
        }
    }
}

void setup() {
    Serial.begin(115200);
    net.connectWiFi(WIFI_SSID, WIFI_PASS);
    net.beginGatewayHub("home-sensors", "ha-gateway");
#ifdef USE_PUBSUBCLIENT
    g_mqtt.setServer(MQTT_HOST, MQTT_PORT);
    g_mqtt.setBufferSize(512);
    g_mqtt.setCallback(handleMqttCommand);
#endif
}

void loop() {
    net.update();
#ifdef USE_PUBSUBCLIENT
    if (net.isWiFiConnected()) {
        if (!g_mqtt.connected() && g_mqtt.connect("apn-ha-gateway", MQTT_USER, MQTT_PASS)) {
            g_mqtt.subscribe("apn/+/+/set");
        }
        g_mqtt.loop();
    }
#endif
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
```

---

### Example 7: Database HTTP Batch & InfluxDB Gateway

**File**: `examples/07_DatabaseHttpBatchGateway/07_DatabaseHttpBatchGateway.ino`  
**Use case**: Collect telemetry from many battery sensors over ESP-NOW and flush batched JSON arrays (`apn::formatJsonBatch`) to PostgreSQL/Supabase/REST APIs or InfluxDB Line Protocol (`apn::formatInfluxLine`) every 5 seconds—while ESP32's FreeRTOS background pump keeps sleepy-node ACKs sub-10 ms during slow HTTPS uploads.

```cpp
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

AutoPairingNetwork net;
uint32_t g_lastFlushMs = 0;

bool postToDatabase(const char* contentType, const char* body, size_t bodyLen) {
#ifdef USE_ESP_HTTPCLIENT
    HTTPClient http;
    WiFiClient client;
    if (!http.begin(client, DB_ENDPOINT_URL)) return false;
    http.addHeader("Content-Type", contentType);
    http.addHeader("Authorization", String("Bearer ") + DB_API_TOKEN);
    int code = http.POST(reinterpret_cast<const uint8_t*>(body), bodyLen);
    http.end();
    return code >= 200 && code < 300;
#else
    Serial.println(body);
    return true;
#endif
}

void setup() {
    Serial.begin(115200);
    net.connectWiFi(WIFI_SSID, WIFI_PASS);
    net.beginGatewayHub("home-sensors", "db-gateway");
}

void loop() {
    net.update();
    if (net.isWiFiConnected() && net.uplinkCount() > 0 &&
        ((millis() - g_lastFlushMs) >= 5000UL || net.uplinkCount() >= 10)) {
        g_lastFlushMs = millis();
        char jsonBatch[1536];
        size_t itemCount = 0;
        size_t len = apn::formatJsonBatch(jsonBatch, sizeof(jsonBatch), net, 10, &itemCount);
        if (len > 0) {
            postToDatabase("application/json", jsonBatch, len);
        }
    }
    delay(10);
}
```

---

### Example 8: ESP32 Dual-Transport Bridge (ESP-NOW + WiFi UDP Hub)

**Use case**: Run a single ESP32 Hub that collects data from **both** battery-powered ESP-NOW sensors **and** Arduino UNO R4 WiFi / Pico W boards on your WiFi network—and lets them even send commands to each other!

```cpp
#define APN_NO_PLATFORM_TRANSPORT
#include <AutoPairingNetwork.h>
#include <platform/TransportEsp32.h>
#include <platform/TransportArduinoUdp.h>

const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";

apn::TransportEsp32 espNowTransport;
apn::TransportArduinoUdp udpTransport(4210);
apn::DualTransport dualBridge(&espNowTransport, &udpTransport);
apn::StorageEsp32 storage;
apn::Engine hub;

void setup() {
    Serial.begin(115200);

    // Connect ESP32 to WiFi router in AP_STA or STA mode so UDP & ESP-NOW share the router's channel
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    while (WiFi.status() != WL_CONNECTED) {
        delay(250);
    }

    hub.onData([](const apn::PacketInfo& info, const uint8_t* data, size_t len) {
        Serial.printf("[BRIDGE] Received %u bytes from %s (ID=%u)\n",
                      (unsigned)len, info.srcName, info.srcId);
    });

    apn::Config cfg;
    cfg.role = apn::ROLE_HUB;
    cfg.nodeId = APN_HUB_NODE_ID;
    cfg.channel = static_cast<uint8_t>(WiFi.channel());  // Match connected router's channel!
    cfg.setNetworkName("home-sensors");
    cfg.setNodeName("bridge-hub");

    if (hub.begin(cfg, &dualBridge, &storage)) {
        Serial.printf("Dual Bridge Hub ready on WiFi ch=%u, IP=%s\n",
                      hub.getChannel(), WiFi.localIP().toString().c_str());
    }
}

void loop() {
    hub.update();
}
```

---

### Example 9: Custom Radio Transport (`CallbackTransport` for LoRa / nRF24 / Serial)

**Use case**: Run the exact same auto-pairing, ACK, Mailbox, and command routing engine over any custom radio module (LoRa SX127x/SX126x, nRF24L01+, HC-12, RS-485, or UART).

```cpp
#define APN_NO_PLATFORM_TRANSPORT
#include <AutoPairingNetwork.h>

apn::CallbackTransport customRadio;
AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);

    // Assign a unique 6-byte address for this node (e.g. from chip ID or EEPROM)
    const uint8_t myAddr[6] = {0xAA, 0xBB, 0xCC, 0x00, 0x00, 0x02};
    customRadio.setLocalMac(myAddr);
    customRadio.setSupportsChannelScan(false);  // Set true if your radio switches channels

    customRadio.setSendCallback([](void* user, const uint8_t dstMac[6], const uint8_t* data, size_t len) -> bool {
        (void)user;
        (void)dstMac;
        // Write [data, len] to your LoRa / nRF24 / Serial module here
        // lora.beginPacket(); lora.write(data, len); return lora.endPacket() == 1;
        (void)data;
        (void)len;
        return true;
    });

    customRadio.setPollCallback([](void* user, apn::CallbackTransport* self) {
        (void)user;
        (void)self;
        // If your radio received a packet into buf[n]:
        // uint8_t senderMac[6] = ...;
        // self->pushIncoming(senderMac, buf, n, rssiDbm);
    });

    net.beginNode("lora-sensors", "field-node-1", &customRadio);
}

void loop() {
    net.update();
}
```

---

## 8. Best Practices & Troubleshooting

### Deep-Sleep Battery Optimization
- **Remove `delay(...)` in `setup()` on production battery sensors**: In `02_DeepSleepSensorNode.ino`, `Serial.begin` + `delay(50)` is only for debugging. Removing Serial delays lets ESP32 wake, read a fast sensor, transmit over ESP-NOW, receive `DATA_ACK`, and re-enter deep sleep in ~15–25 ms total.
- **Avoid `WiFi.begin()` on ESP-NOW sleepy nodes**: `TransportEsp32` and `TransportEsp8266` set `WiFi.persistent(false)` and configure raw `WIFI_STA` without associating with an AP, saving hundreds of milliseconds and flash wear.
- **ESP8266 Deep Sleep Wiring**: Remember to connect `GPIO16` (`D0`) to `RST` on ESP8266 boards so the RTC timer can wake the chip from `ESP.deepSleep()`.

### Mixing Different CPU Architectures (Struct Packing)
If an **8-bit AVR / 32-bit ARM / ESP32 / ESP8266** network exchanges C++ structs via `sendData(myStruct)` and `apn::unpack(data, len, myStruct)`, wrap your shared struct in `#pragma pack(push, 1)` and use fixed-width integer types (`int16_t`, `uint32_t`, etc.) so struct padding matches identically on every board:

```cpp
#pragma pack(push, 1)
struct SensorReading {
    int16_t tempC_x100;   // e.g. 2345 = 23.45 C
    uint16_t humidity_x10;
    uint16_t batteryMv;
};
#pragma pack(pop)
```

### Hub Coexisting with a Home WiFi Router
On ESP32 and ESP8266, the WiFi radio has a single RF transceiver, so when the Hub is connected to a WiFi router (`WiFi.status() == WL_CONNECTED`), ESP-NOW **must** operate on the router's channel.
- Always call `WiFi.begin(ssid, pass)` and wait for `WL_CONNECTED` **before** calling `net.beginHub("home-sensors", WiFi.channel())`.
- Nodes automatically scan channels `1..13`, find the Hub on whichever channel the router chose, and automatically re-scan if the router later switches channels.

### Common Return Codes & Fixes

| Symptom | Cause | Solution |
| :--- | :--- | :--- |
| `sendCommand` returns `QUEUED_FOR_WAKE` for an always-on node | Node was unreachable / powered off or paired as `ROLE_SLEEPY_NODE` | Check node power/range, ensure `loop()` calls `net.update()`, or pass `queueIfAsleep = false` if you do not want queueing |
| `sendCommand` returns `FAILED_PAYLOAD_TOO_LARGE` | Queued Mailbox payload exceeded `APN_MAX_CMD_QUEUE_PAYLOAD` (`64` B) or live payload exceeded `234` B | Shorten payload or define `#define APN_MAX_CMD_QUEUE_PAYLOAD 128` before including header |
| `sendCommand` returns `FAILED_QUEUE_FULL` | Hub Mailbox reached `APN_MAILBOX_SIZE` (`12` pending entries) | Increase `#define APN_MAILBOX_SIZE 24` or call `net.clearMailboxFor(nodeId)` |
| Node fails to pair | Mismatched `networkName` / `networkId`, or Hub channel outside `minChannel..maxChannel` | Verify exact same `networkName` string on Hub & Node; check Hub channel is `1..13` |
| Compile error passing string literal to `sendData("hi")` | Intentional `static_assert` prevents accidentally transmitting a pointer size instead of string bytes | Use `net.sendText("hi")` or `net.sendData(ptr, len)` |
