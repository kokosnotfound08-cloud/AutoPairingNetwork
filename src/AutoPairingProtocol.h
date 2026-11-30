#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AutoPairingConfig.h"

namespace apn {
namespace proto {

static const uint8_t MAGIC = 0xA9u;
static const uint8_t VERSION = 0x01u;

enum PacketType {
    PKT_PAIR_REQ = 0x01,
    PKT_PAIR_RESP = 0x02,
    PKT_DATA = 0x10,
    PKT_DATA_ACK = 0x11,
    PKT_CMD = 0x20,
    PKT_CMD_ACK = 0x21,
    PKT_POLL = 0x30,
    PKT_POLL_RESP = 0x31,
    PKT_PEER_REQ = 0x40,
    PKT_PEER_RESP = 0x41
};

static const uint8_t FLAG_ACK_REQUESTED = 0x01u;
static const uint8_t FLAG_SLEEPY_NODE = 0x02u;
static const uint8_t FLAG_HAS_PENDING_CMD = 0x04u;
static const uint8_t FLAG_ROUTED_VIA_HUB = 0x08u;
static const uint8_t FLAG_IS_BROADCAST = 0x10u;
static const uint8_t FLAG_WAS_QUEUED = 0x20u;

// Reserved high command IDs (0xF0..0xFF) for built-in easy remote controls.
// User application command IDs 0x01..0xEF never collide with these.
static const uint8_t SYS_CMD_SWITCH = 0xF0u;    // [action: 0=OFF, 1=ON, 2=TOGGLE]
static const uint8_t SYS_CMD_TEXT = 0xF1u;      // UTF-8/ASCII text string
static const uint8_t SYS_CMD_VALUE = 0xF2u;     // 4-byte LE float
static const uint8_t SYS_CMD_PIN = 0xF3u;       // [pin:1B, level:1B]
static const uint8_t SYS_CMD_SLEEP_MS = 0xF4u;  // 4-byte LE uint32_t sleep ms

static const size_t PAIR_REQ_LEN = 22;
static const size_t PAIR_RESP_LEN = 20;
static const size_t CMD_ACK_LEN = 2;
static const size_t POLL_RESP_LEN = 1;
static const size_t PEER_REQ_LEN = 18;
static const size_t PEER_RESP_LEN = 10;

inline void writeU16LE(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

inline uint16_t readU16LE(const uint8_t* src) {
    return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline void writeU32LE(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

inline uint32_t readU32LE(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

inline void copyFixedName(uint8_t* dst, const char* name) {
    memset(dst, 0, APN_MAX_NODE_NAME_LEN);
    if (!name) {
        return;
    }
    for (size_t i = 0; i < APN_MAX_NODE_NAME_LEN - 1 && name[i] != '\0'; ++i) {
        dst[i] = static_cast<uint8_t>(name[i]);
    }
}

inline void readFixedName(char* dst, const uint8_t* src) {
    memset(dst, 0, APN_MAX_NODE_NAME_LEN);
    for (size_t i = 0; i < APN_MAX_NODE_NAME_LEN - 1 && src[i] != 0; ++i) {
        dst[i] = static_cast<char>(src[i]);
    }
}

/**
 * CRC-16-CCITT (poly 0x1021, init 0xFFFF).
 */
inline uint16_t crc16Ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

/**
 * Standard IEEE 802.3 CRC-32 (poly 0xEDB88320 reflected).
 */
inline uint32_t crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

struct FrameHeader {
    uint16_t networkId;
    uint8_t type;
    uint8_t flags;
    uint16_t srcId;
    uint16_t dstId;
    uint16_t seq;
    uint8_t payloadLen;
};

/**
 * Encodes a complete frame (header + payload + CRC16) into outBuf.
 * Returns total byte length (APN_HEADER_SIZE + payloadLen), or 0 on overflow.
 */
inline size_t encodeFrame(uint8_t* outBuf,
                          size_t outCapacity,
                          const FrameHeader& hdr,
                          const uint8_t* payload) {
    if (!outBuf || hdr.payloadLen > APN_MAX_PAYLOAD_SIZE) {
        return 0;
    }
    const size_t totalLen = static_cast<size_t>(APN_HEADER_SIZE) + hdr.payloadLen;
    if (totalLen > outCapacity || totalLen > APN_MAX_FRAME_SIZE) {
        return 0;
    }

    outBuf[0] = MAGIC;
    outBuf[1] = VERSION;
    writeU16LE(outBuf + 2, hdr.networkId);
    outBuf[4] = hdr.type;
    outBuf[5] = hdr.flags;
    writeU16LE(outBuf + 6, hdr.srcId);
    writeU16LE(outBuf + 8, hdr.dstId);
    writeU16LE(outBuf + 10, hdr.seq);
    outBuf[12] = hdr.payloadLen;

    if (hdr.payloadLen > 0 && payload != nullptr) {
        memcpy(outBuf + APN_HEADER_SIZE, payload, hdr.payloadLen);
    }

    // Compute CRC-16 over header bytes [0..12] and payload bytes [15..15+payloadLen-1]
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < 13; ++i) {
        crc ^= static_cast<uint16_t>(outBuf[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                    : static_cast<uint16_t>(crc << 1);
        }
    }
    for (size_t i = 0; i < hdr.payloadLen; ++i) {
        crc ^= static_cast<uint16_t>(outBuf[APN_HEADER_SIZE + i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                    : static_cast<uint16_t>(crc << 1);
        }
    }
    writeU16LE(outBuf + 13, crc);
    return totalLen;
}

/**
 * Validates and decodes an incoming raw frame.
 * outPayload points directly inside frameBuf (zero-copy).
 */
inline bool decodeFrame(const uint8_t* frameBuf,
                        size_t frameLen,
                        FrameHeader& outHdr,
                        const uint8_t*& outPayload) {
    if (!frameBuf || frameLen < APN_HEADER_SIZE || frameLen > APN_MAX_FRAME_SIZE) {
        return false;
    }
    if (frameBuf[0] != MAGIC || frameBuf[1] != VERSION) {
        return false;
    }
    const uint8_t payloadLen = frameBuf[12];
    if (payloadLen > APN_MAX_PAYLOAD_SIZE) {
        return false;
    }
    if (static_cast<size_t>(APN_HEADER_SIZE) + payloadLen != frameLen) {
        return false;
    }

    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < 13; ++i) {
        crc ^= static_cast<uint16_t>(frameBuf[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                    : static_cast<uint16_t>(crc << 1);
        }
    }
    for (size_t i = 0; i < payloadLen; ++i) {
        crc ^= static_cast<uint16_t>(frameBuf[APN_HEADER_SIZE + i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                                    : static_cast<uint16_t>(crc << 1);
        }
    }

    const uint16_t expectedCrc = readU16LE(frameBuf + 13);
    if (crc != expectedCrc) {
        return false;
    }

    outHdr.networkId = readU16LE(frameBuf + 2);
    outHdr.type = frameBuf[4];
    outHdr.flags = frameBuf[5];
    outHdr.srcId = readU16LE(frameBuf + 6);
    outHdr.dstId = readU16LE(frameBuf + 8);
    outHdr.seq = readU16LE(frameBuf + 10);
    outHdr.payloadLen = payloadLen;
    outPayload = (payloadLen > 0) ? (frameBuf + APN_HEADER_SIZE) : nullptr;
    return true;
}

inline uint16_t deriveNodeIdFromMac(const uint8_t mac[6]) {
    uint16_t id = crc16Ccitt(mac, 6);
    if (id == 0u || id == APN_HUB_NODE_ID || id == APN_BROADCAST_NODE_ID) {
        id = static_cast<uint16_t>((id + 2u) & 0xFFFEu);
        if (id == 0u) {
            id = 2u;
        }
    }
    return id;
}

}  // namespace proto
}  // namespace apn
