#pragma once

#include <stddef.h>
#include <stdint.h>

#include "AutoPairingConfig.h"
#include "AutoPairingProtocol.h"
#include "AutoPairingStorage.h"
#include "AutoPairingTelemetry.h"
#include "AutoPairingTransport.h"
#include "AutoPairingTypes.h"

namespace apn {

class Engine {
public:
    typedef void (*LockFn)(void* ctx);

    Engine();

    bool begin(const Config& cfg, ITransport* transport, IStorage* storage = nullptr);
    void end();

    /**
     * Optional recursive mutex hooks for multi-threaded RTOS usage (e.g. ESP32
     * background protocol task). Must be a recursive lock.
     */
    void setLockCallbacks(LockFn lockFn, LockFn unlockFn, void* ctx);

    /**
     * Must be called regularly in loop() on Hub and always-on nodes.
     */
    void update();

    // --- Pairing ---
    bool pairNow();
    bool isPaired() const { return paired_; }
    void clearPairing();

    // --- Telemetry (Node -> Hub) ---
    bool sendData(const void* data, size_t len, bool requireAck = true);

    template <typename T>
    bool sendData(const T& payload, bool requireAck = true) {
        static_assert(!detail::IsPointer<T>::value,
                      "Do not pass a pointer/string literal to sendData<T>(); use sendText() or sendData(ptr, len)");
        static_assert(sizeof(T) <= APN_MAX_PAYLOAD_SIZE,
                      "Payload struct exceeds APN_MAX_PAYLOAD_SIZE (235 bytes)");
        return sendData(static_cast<const void*>(&payload), sizeof(T), requireAck);
    }

    bool sendText(const char* text, bool requireAck = true);
    bool sendTelemetry(const Telemetry& telemetry, bool requireAck = true);

    // --- Commands (Hub -> Node, or Node -> Node via Hub/Direct) ---
    DeliveryStatus sendCommand(uint16_t targetNodeId,
                               uint8_t commandId,
                               const void* payload = nullptr,
                               size_t len = 0,
                               bool queueIfAsleep = true);

    template <typename T>
    DeliveryStatus sendCommand(uint16_t targetNodeId,
                               uint8_t commandId,
                               const T& payload,
                               bool queueIfAsleep = true) {
        static_assert(!detail::IsPointer<T>::value,
                      "Do not pass a pointer/string literal to sendCommand<T>(); use sendCommand(target, cmdId, ptr, len)");
        static_assert(sizeof(T) <= APN_MAX_PAYLOAD_SIZE - 1,
                      "Command payload struct exceeds max command payload (234 bytes)");
        return sendCommand(targetNodeId, commandId, static_cast<const void*>(&payload), sizeof(T), queueIfAsleep);
    }

    DeliveryStatus sendCommand(const char* targetName,
                               uint8_t commandId,
                               const void* payload = nullptr,
                               size_t len = 0,
                               bool queueIfAsleep = true);

    template <typename T>
    DeliveryStatus sendCommand(const char* targetName,
                               uint8_t commandId,
                               const T& payload,
                               bool queueIfAsleep = true) {
        static_assert(!detail::IsPointer<T>::value,
                      "Do not pass a pointer/string literal to sendCommand<T>(); use sendCommand(targetName, cmdId, ptr, len)");
        static_assert(sizeof(T) <= APN_MAX_PAYLOAD_SIZE - 1,
                      "Command payload struct exceeds max command payload (234 bytes)");
        return sendCommand(targetName, commandId, static_cast<const void*>(&payload), sizeof(T), queueIfAsleep);
    }

    // --- Deep Sleep & Inbox ---
    bool checkInbox();
    bool deepSleep(uint32_t durationMs);
    void preventSleep() { sleepPrevented_ = true; }
    void allowSleep() { sleepPrevented_ = false; }
    bool isSleepPrevented() const { return sleepPrevented_; }
    uint32_t getSleepOverrideMs() const { return sleepOverrideMs_; }
    void setSleepOverrideMs(uint32_t ms);

    // --- Callbacks ---
    void onData(const DataCallback& cb) { dataCb_ = cb; }
    void onCommand(const CommandCallback& cb) { cmdCb_ = cb; }
    void onNodePaired(const PairedCallback& cb) { pairedCb_ = cb; }
    void onPeerEvent(const NodeEventCallback& cb) { peerEventCb_ = cb; }

    // --- Hub Registry, Mailbox & Gateway Uplink Queue ---
    size_t nodeCount() const;
    const NodeInfo* getNodeByIndex(size_t index) const;
    const NodeInfo* findNodeById(uint16_t nodeId) const;
    const NodeInfo* findNodeByName(const char* name) const;
    size_t pendingMailboxCount(uint16_t targetNodeId = 0) const;
    void clearMailboxFor(uint16_t targetNodeId);

    void setUplinkQueueEnabled(bool enabled);
    bool isUplinkQueueEnabled() const { return config_.enableUplinkQueue; }
    size_t uplinkCount() const;
    bool peekUplink(UplinkPacket& out) const;
    bool popUplink(UplinkPacket& out);
    bool dropUplink();
    void clearUplink();

    bool isHaMetricDiscovered(uint16_t nodeId, uint8_t metricBit) const;
    void markHaMetricDiscovered(uint16_t nodeId, uint8_t metricBit);

    // --- Identity & Diagnostics ---
    uint16_t getNodeId() const { return config_.nodeId; }
    uint8_t getChannel() const { return config_.channel; }
    NodeRole getRole() const { return config_.role; }
    void getLocalMac(uint8_t outMac[6]) const;
    void getHubMac(uint8_t outMac[6]) const;
    const Config& getConfig() const { return config_; }
    const Stats& getStats() const { return stats_; }
    void resetStats() { stats_ = Stats(); }

private:
    struct PeerCacheEntry {
        bool inUse;
        uint16_t nodeId;
        uint8_t mac[6];
        char name[APN_MAX_NODE_NAME_LEN];
        bool sleepy;
        uint32_t updatedMs;
    };

    struct RecentCmdEntry {
        bool inUse;
        uint16_t srcId;
        uint16_t lastSeq;
        uint8_t lastAckStatus;
        uint32_t updatedMs;
    };

    struct MailboxInFlightState {
        bool inFlight;
        uint16_t seq;
        uint32_t sentMs;
        uint8_t retries;
    };

    static void onTransportRx(void* ctx,
                              const uint8_t srcMac[6],
                              const uint8_t* data,
                              size_t len,
                              int8_t rssi);

    void handleFrame(const uint8_t srcMac[6], const uint8_t* data, size_t len, int8_t rssi);
    void handlePairReq(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload, int8_t rssi);
    void handlePairResp(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload);
    void handleData(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload, int8_t rssi);
    void handleDataAck(const uint8_t srcMac[6], const proto::FrameHeader& hdr);
    void handleCmd(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload, int8_t rssi);
    void handleCmdAck(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload);
    void handlePoll(const uint8_t srcMac[6], const proto::FrameHeader& hdr, int8_t rssi);
    void handlePollResp(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload);
    void handlePeerReq(const uint8_t srcMac[6], const proto::FrameHeader& hdr, const uint8_t* payload);
    void handlePeerResp(const proto::FrameHeader& hdr, const uint8_t* payload);

    bool sendFrame(const uint8_t dstMac[6],
                   uint8_t type,
                   uint8_t flags,
                   uint16_t srcId,
                   uint16_t dstId,
                   uint16_t seq,
                   const void* payload,
                   size_t payloadLen);

    bool sendDataOnce(const void* data, size_t len, bool requireAck);
    bool sendCmdWaitAck(const uint8_t dstMac[6],
                        uint16_t srcId,
                        uint16_t dstId,
                        uint8_t flags,
                        uint8_t commandId,
                        const void* payload,
                        size_t len,
                        uint16_t timeoutMs,
                        uint8_t maxRetries,
                        uint8_t& outAckStatus);

    bool queryPeerFromHub(uint16_t targetNodeId, const char* targetName, PeerCacheEntry& out);
    void listenForMailbox(uint16_t initialWindowMs);
    void persistState(bool saveFlash);
    uint16_t nextSeq();
    bool isSleepy() const { return config_.role == ROLE_SLEEPY_NODE; }

    // Hub helpers
    NodeInfo* upsertNode(const uint8_t mac[6],
                         uint16_t requestedId,
                         const char* name,
                         bool sleepy,
                         uint8_t capabilities,
                         uint32_t wakeIntervalMs,
                         int8_t rssi);
    NodeInfo* findNodeMutable(uint16_t nodeId);
    NodeInfo* findNodeByMacMutable(const uint8_t mac[6]);
    NodeInfo* findNodeByNameMutable(const char* name);

    DeliveryStatus enqueueMailbox(uint16_t targetNodeId,
                                  uint16_t srcNodeId,
                                  uint8_t commandId,
                                  const void* payload,
                                  size_t len);
    uint8_t countMailboxInternal(uint16_t targetNodeId) const;
    void flushNextMailboxFor(uint16_t targetNodeId);
    void pumpMailboxInFlight();

    // Node helpers
    void cachePeer(uint16_t nodeId, const uint8_t mac[6], const char* name, bool sleepy);
    const PeerCacheEntry* findCachedPeerById(uint16_t nodeId) const;
    const PeerCacheEntry* findCachedPeerByName(const char* name) const;
    struct ScopedLock {
        const Engine* self;
        explicit ScopedLock(const Engine* e) : self(e) {
            if (self && self->lockFn_) self->lockFn_(self->lockCtx_);
        }
        ~ScopedLock() {
            if (self && self->unlockFn_) self->unlockFn_(self->lockCtx_);
        }
    };

    void enqueueUplink(const NodeInfo& node,
                       const uint8_t srcMac[6],
                       uint16_t seq,
                       int8_t rssi,
                       const uint8_t* payload,
                       size_t len);

    bool isDuplicateCmd(uint16_t srcId, uint16_t seq, uint8_t* outAckStatus = nullptr) const;
    void recordRecentCmd(uint16_t srcId, uint16_t seq, uint8_t ackStatus);

    Config config_;
    ITransport* transport_;
    IStorage* storage_;
    MemoryStorage fallbackStorage_;
    LockFn lockFn_;
    LockFn unlockFn_;
    void* lockCtx_;

    bool started_;
    bool paired_;
    bool sleepPrevented_;
    bool routingInProgress_;

    uint8_t localMac_[6];
    uint8_t hubMac_[6];
    uint8_t lastKnownChannel_;
    uint8_t consecutiveFailures_;
    uint16_t txSeq_;
    uint32_t sleepOverrideMs_;

    // Synchronous wait trackers
    bool waitingPairResp_;
    bool pairRespReceived_;
    uint8_t pairRespPendingCount_;

    bool waitingDataAck_;
    uint16_t waitingDataSeq_;
    bool dataAckReceived_;
    bool dataAckHasPendingCmd_;

    bool waitingPollResp_;
    uint16_t waitingPollSeq_;
    bool pollRespReceived_;
    uint8_t pollRespPendingCount_;

    bool waitingCmdAck_;
    uint16_t waitingCmdSeq_;
    uint8_t waitingCmdId_;
    bool cmdAckReceived_;
    uint8_t cmdAckStatus_;

    bool waitingPeerResp_;
    uint16_t waitingPeerSeq_;
    bool peerRespReceived_;
    PeerCacheEntry peerRespResult_;

    bool mailboxCmdArrived_;
    bool mailboxMorePending_;

    // Tables
    NodeInfo nodes_[APN_MAX_NODES];
    MailboxEntry mailbox_[APN_MAILBOX_SIZE];
    MailboxInFlightState mailboxFlight_[APN_MAILBOX_SIZE];
    PeerCacheEntry peerCache_[APN_PEER_CACHE_SIZE];
    RecentCmdEntry recentCmds_[4];

#if APN_UPLINK_QUEUE_SIZE > 0
    UplinkPacket uplinkQueue_[APN_UPLINK_QUEUE_SIZE];
    size_t uplinkHead_;
    size_t uplinkTail_;
    size_t uplinkCount_;
#endif

    // Callbacks
    DataCallback dataCb_;
    CommandCallback cmdCb_;
    PairedCallback pairedCb_;
    NodeEventCallback peerEventCb_;

    Stats stats_;
};

}  // namespace apn
