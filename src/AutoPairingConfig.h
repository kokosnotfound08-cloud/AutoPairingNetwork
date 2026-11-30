#pragma once

#include <stddef.h>
#include <stdint.h>

#ifndef APN_MAX_FRAME_SIZE
#define APN_MAX_FRAME_SIZE 250
#endif

#ifndef APN_HEADER_SIZE
#define APN_HEADER_SIZE 15
#endif

#ifndef APN_MAX_PAYLOAD_SIZE
#define APN_MAX_PAYLOAD_SIZE (APN_MAX_FRAME_SIZE - APN_HEADER_SIZE)
#endif

#ifndef APN_MAX_NODE_NAME_LEN
#define APN_MAX_NODE_NAME_LEN 16
#endif

#ifndef APN_MAX_NODES
#define APN_MAX_NODES 24
#endif

#ifndef APN_MAILBOX_SIZE
#define APN_MAILBOX_SIZE 12
#endif

#ifndef APN_MAX_CMD_QUEUE_PAYLOAD
#define APN_MAX_CMD_QUEUE_PAYLOAD 64
#endif

#ifndef APN_PEER_CACHE_SIZE
#define APN_PEER_CACHE_SIZE 8
#endif

#ifndef APN_RX_QUEUE_SIZE
#define APN_RX_QUEUE_SIZE 8
#endif

#ifndef APN_HUB_NODE_ID
#define APN_HUB_NODE_ID 1
#endif

#ifndef APN_BROADCAST_NODE_ID
#define APN_BROADCAST_NODE_ID 0xFFFFu
#endif

#ifndef APN_DEFAULT_UDP_PORT
#define APN_DEFAULT_UDP_PORT 4210
#endif

#ifndef APN_DEFAULT_NETWORK_ID
#define APN_DEFAULT_NETWORK_ID 0x4150u
#endif

#ifndef APN_UPLINK_QUEUE_SIZE
#if defined(ARDUINO_ARCH_ESP32)
#define APN_UPLINK_QUEUE_SIZE 24
#elif defined(ARDUINO_ARCH_ESP8266)
#define APN_UPLINK_QUEUE_SIZE 12
#else
#define APN_UPLINK_QUEUE_SIZE 8
#endif
#endif

#ifndef APN_UPLINK_PAYLOAD_MAX
#if defined(ARDUINO_ARCH_ESP32)
#define APN_UPLINK_PAYLOAD_MAX 128
#else
#define APN_UPLINK_PAYLOAD_MAX 96
#endif
#endif

#ifndef APN_MAX_TELEMETRY_METRICS
#define APN_MAX_TELEMETRY_METRICS 12
#endif

namespace apn {

enum NodeRole {
    ROLE_HUB = 0,
    ROLE_NODE = 1,
    ROLE_SLEEPY_NODE = 2
};

enum DeliveryStatus {
    DELIVERED_NOW = 0,
    QUEUED_FOR_WAKE = 1,
    FAILED_NOT_PAIRED = 2,
    FAILED_UNREACHABLE = 3,
    FAILED_QUEUE_FULL = 4,
    FAILED_PAYLOAD_TOO_LARGE = 5,
    FAILED_TX_ERROR = 6
};

enum NodeCapabilities {
    CAP_NONE = 0x00,
    CAP_ACTUATOR = 0x01,
    CAP_DISPLAY = 0x02,
    CAP_SENSOR = 0x04,
    CAP_ALWAYS_ON = 0x08
};

/**
 * Deterministic 16-bit FNV-1a hash for deriving a networkId from a human-readable
 * string name (never returns 0).
 */
inline uint16_t fnv1a16(const char* name) {
    if (!name || !name[0]) {
        return APN_DEFAULT_NETWORK_ID;
    }
    uint32_t hash = 2166136261u;
    for (const char* p = name; *p != '\0'; ++p) {
        hash ^= static_cast<uint8_t>(*p);
        hash *= 16777619u;
    }
    uint16_t folded = static_cast<uint16_t>((hash >> 16) ^ (hash & 0xFFFFu));
    return (folded == 0u) ? 1u : folded;
}

struct Config {
    uint16_t networkId;
    uint16_t nodeId;
    char nodeName[APN_MAX_NODE_NAME_LEN];
    NodeRole role;
    uint8_t capabilities;

    uint8_t channel;
    uint8_t minChannel;
    uint8_t maxChannel;
    uint8_t maxPairPasses;
    uint16_t pairChannelDwellMs;
    bool pairOnBegin;

    uint8_t maxRetries;
    uint16_t ackTimeoutMs;
    uint16_t mailboxListenWindowMs;
    uint16_t mailboxItemStaleMs;
    uint32_t wakeIntervalMs;

    bool autoRePairOnSendFail;
    uint8_t rePairAfterFailures;
    bool persistToFlash;

    bool wifiCoexistence;
    bool enableUplinkQueue;
    bool ackBeforeCallback;
    bool prioritizeCommonWifiChannels;

    bool useEncryption;
    uint8_t pmk[16];
    uint8_t lmk[16];

    Config()
        : networkId(APN_DEFAULT_NETWORK_ID),
          nodeId(0),
          role(ROLE_NODE),
          capabilities(CAP_NONE),
          channel(1),
          minChannel(1),
          maxChannel(13),
          maxPairPasses(2),
          pairChannelDwellMs(45),
          pairOnBegin(true),
          maxRetries(3),
          ackTimeoutMs(35),
          mailboxListenWindowMs(40),
          mailboxItemStaleMs(0),
          wakeIntervalMs(0),
          autoRePairOnSendFail(true),
          rePairAfterFailures(2),
          persistToFlash(true),
          wifiCoexistence(true),
          enableUplinkQueue(false),
          ackBeforeCallback(false),
          prioritizeCommonWifiChannels(true),
          useEncryption(false) {
        for (size_t i = 0; i < APN_MAX_NODE_NAME_LEN; ++i) {
            nodeName[i] = '\0';
        }
        for (size_t i = 0; i < 16; ++i) {
            pmk[i] = 0;
            lmk[i] = 0;
        }
    }

    void setNetworkName(const char* name) {
        networkId = fnv1a16(name);
    }

    void setNodeName(const char* name) {
        for (size_t i = 0; i < APN_MAX_NODE_NAME_LEN; ++i) {
            nodeName[i] = '\0';
        }
        if (!name) {
            return;
        }
        for (size_t i = 0; i < APN_MAX_NODE_NAME_LEN - 1 && name[i] != '\0'; ++i) {
            nodeName[i] = name[i];
        }
    }
};

}  // namespace apn
