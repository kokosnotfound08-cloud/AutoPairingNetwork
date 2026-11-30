#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AutoPairingConfig.h"
#include "AutoPairingProtocol.h"

namespace apn {

struct PersistedPairingState {
    uint32_t magic;
    uint16_t version;
    uint16_t networkId;
    uint16_t assignedNodeId;
    uint8_t hubMac[6];
    uint8_t channel;
    uint8_t lastKnownChannel;
    uint8_t consecutiveFailures;
    uint8_t reserved;
    uint16_t txSeq;
    uint32_t sleepOverrideMs;
    uint32_t crc32;

    static const uint32_t STATE_MAGIC = 0x41504E31u;  // "APN1"
    static const uint16_t STATE_VERSION = 2u;

    PersistedPairingState() {
        clear();
    }

    void clear() {
        magic = STATE_MAGIC;
        version = STATE_VERSION;
        networkId = 0;
        assignedNodeId = 0;
        memset(hubMac, 0, sizeof(hubMac));
        channel = 0;
        lastKnownChannel = 0;
        consecutiveFailures = 0;
        reserved = 0;
        txSeq = 1;
        sleepOverrideMs = 0;
        crc32 = 0;
    }

    void updateCrc() {
        magic = STATE_MAGIC;
        version = STATE_VERSION;
        crc32 = 0;
        crc32 = proto::crc32(reinterpret_cast<const uint8_t*>(this),
                             sizeof(PersistedPairingState) - sizeof(uint32_t));
    }

    bool isValidFor(uint16_t expectedNetworkId) const {
        if (magic != STATE_MAGIC || version != STATE_VERSION) {
            return false;
        }
        if (networkId != expectedNetworkId || assignedNodeId == 0 || channel == 0) {
            return false;
        }
        const uint32_t computed = proto::crc32(
            reinterpret_cast<const uint8_t*>(this),
            sizeof(PersistedPairingState) - sizeof(uint32_t));
        return computed == crc32;
    }
};

class IStorage {
public:
    virtual ~IStorage() {}

    virtual bool loadRtc(PersistedPairingState& out) = 0;
    virtual bool saveRtc(const PersistedPairingState& in) = 0;
    virtual void clearRtc() = 0;

    virtual bool loadFlash(PersistedPairingState& out) {
        (void)out;
        return false;
    }

    virtual bool saveFlash(const PersistedPairingState& in) {
        (void)in;
        return false;
    }

    virtual void clearFlash() {}
};

class MemoryStorage : public IStorage {
public:
    MemoryStorage() : hasRtc_(false), hasFlash_(false) {}

    bool loadRtc(PersistedPairingState& out) override {
        if (!hasRtc_) {
            return false;
        }
        out = rtc_;
        return true;
    }

    bool saveRtc(const PersistedPairingState& in) override {
        rtc_ = in;
        hasRtc_ = true;
        return true;
    }

    void clearRtc() override {
        rtc_.clear();
        hasRtc_ = false;
    }

    bool loadFlash(PersistedPairingState& out) override {
        if (!hasFlash_) {
            return false;
        }
        out = flash_;
        return true;
    }

    bool saveFlash(const PersistedPairingState& in) override {
        flash_ = in;
        hasFlash_ = true;
        return true;
    }

    void clearFlash() override {
        flash_.clear();
        hasFlash_ = false;
    }

private:
    PersistedPairingState rtc_;
    PersistedPairingState flash_;
    bool hasRtc_;
    bool hasFlash_;
};

}  // namespace apn
