#include "AutoPairingEngine.h"

#include <string.h>

#include "platform/PlatformHal.h"

namespace apn {

static const uint8_t BROADCAST_MAC[6] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};

static bool isZeroMac(const uint8_t mac[6]) {
    for (size_t i = 0; i < 6; ++i) {
        if (mac[i] != 0u) return false;
    }
    return true;
}

static bool equalsFixedName(const char* a, const char* b) {
    if (!a || !b) return false;
    return strncmp(a, b, APN_MAX_NODE_NAME_LEN) == 0;
}

static void pushUniqueChannel(uint8_t* list,
                              size_t& count,
                              size_t cap,
                              uint8_t minCh,
                              uint8_t maxCh,
                              uint8_t ch) {
    if (ch < minCh || ch > maxCh || count >= cap) {
        return;
    }
    for (size_t i = 0; i < count; ++i) {
        if (list[i] == ch) {
            return;
        }
    }
    list[count++] = ch;
}

Engine::Engine()
    : transport_(nullptr),
      storage_(nullptr),
      lockFn_(nullptr),
      unlockFn_(nullptr),
      lockCtx_(nullptr),
      started_(false),
      paired_(false),
      sleepPrevented_(false),
      routingInProgress_(false),
      lastKnownChannel_(0),
      consecutiveFailures_(0),
      txSeq_(1),
      sleepOverrideMs_(0),
      waitingPairResp_(false),
      pairRespReceived_(false),
      pairRespPendingCount_(0),
      waitingDataAck_(false),
      waitingDataSeq_(0),
      dataAckReceived_(false),
      dataAckHasPendingCmd_(false),
      waitingPollResp_(false),
      waitingPollSeq_(0),
      pollRespReceived_(false),
      pollRespPendingCount_(0),
      waitingCmdAck_(false),
      waitingCmdSeq_(0),
      waitingCmdId_(0),
      cmdAckReceived_(false),
      cmdAckStatus_(0),
      waitingPeerResp_(false),
      waitingPeerSeq_(0),
      peerRespReceived_(false),
      mailboxCmdArrived_(false),
      mailboxMorePending_(false)
#if APN_UPLINK_QUEUE_SIZE > 0
      ,
      uplinkHead_(0),
      uplinkTail_(0),
      uplinkCount_(0)
#endif
{
    memset(localMac_, 0, sizeof(localMac_));
    memset(hubMac_, 0, sizeof(hubMac_));
    memset(mailboxFlight_, 0, sizeof(mailboxFlight_));
    memset(peerCache_, 0, sizeof(peerCache_));
    memset(recentCmds_, 0, sizeof(recentCmds_));
}

void Engine::setLockCallbacks(LockFn lockFn, LockFn unlockFn, void* ctx) {
    lockFn_ = lockFn;
    unlockFn_ = unlockFn;
    lockCtx_ = ctx;
}

bool Engine::begin(const Config& cfg, ITransport* transport, IStorage* storage) {
    ScopedLock guard(this);
    if (!transport) {
        return false;
    }

    end();

    config_ = cfg;
    transport_ = transport;
    storage_ = storage ? storage : &fallbackStorage_;

    started_ = false;
    paired_ = false;
    sleepPrevented_ = false;
    routingInProgress_ = false;
    lastKnownChannel_ = 0;
    consecutiveFailures_ = 0;
    txSeq_ = 1;
    sleepOverrideMs_ = 0;
    waitingPairResp_ = false;
    pairRespReceived_ = false;
    waitingDataAck_ = false;
    waitingPollResp_ = false;
    waitingCmdAck_ = false;
    waitingPeerResp_ = false;

    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        nodes_[i] = NodeInfo();
    }
    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        mailbox_[i] = MailboxEntry();
        mailboxFlight_[i].inFlight = false;
        mailboxFlight_[i].seq = 0;
        mailboxFlight_[i].sentMs = 0;
        mailboxFlight_[i].retries = 0;
    }
    memset(peerCache_, 0, sizeof(peerCache_));
    memset(recentCmds_, 0, sizeof(recentCmds_));
    memset(hubMac_, 0, sizeof(hubMac_));
#if APN_UPLINK_QUEUE_SIZE > 0
    uplinkHead_ = 0;
    uplinkTail_ = 0;
    uplinkCount_ = 0;
#endif

    transport_->setRxCallback(&Engine::onTransportRx, this);
    if (!transport_->begin(config_)) {
        return false;
    }

    transport_->getLocalMac(localMac_);

    if (config_.role == ROLE_HUB) {
        if (config_.nodeId == 0u) {
            config_.nodeId = APN_HUB_NODE_ID;
        }
        if (config_.channel == 0u) {
            const uint8_t detectedCh = transport_->getChannel();
            config_.channel = (detectedCh >= 1u) ? detectedCh : 1u;
        }
        transport_->setChannel(config_.channel);
        const uint8_t actualCh = transport_->getChannel();
        if (actualCh >= 1u) {
            config_.channel = actualCh;
        }
        transport_->addPeer(BROADCAST_MAC, config_.channel, false);
        paired_ = true;
        started_ = true;
        return true;
    }

    // Node or Sleepy Node: attempt fast restore from RTC first, then Flash
    PersistedPairingState saved;
    bool loaded = storage_->loadRtc(saved);
    if (!loaded || !saved.isValidFor(config_.networkId)) {
        if (config_.persistToFlash) {
            PersistedPairingState flashSaved;
            if (storage_->loadFlash(flashSaved) && flashSaved.isValidFor(config_.networkId)) {
                saved = flashSaved;
                loaded = true;
                storage_->saveRtc(saved);
            }
        }
    }

    if (loaded && saved.isValidFor(config_.networkId) && !isZeroMac(saved.hubMac)) {
        memcpy(hubMac_, saved.hubMac, 6);
        config_.channel = saved.channel;
        if (config_.nodeId == 0u) {
            config_.nodeId = saved.assignedNodeId;
        }
        txSeq_ = (saved.txSeq == 0u) ? 1u : saved.txSeq;
        consecutiveFailures_ = saved.consecutiveFailures;
        lastKnownChannel_ = (saved.lastKnownChannel != 0u) ? saved.lastKnownChannel : saved.channel;
        sleepOverrideMs_ = saved.sleepOverrideMs;

        transport_->setChannel(config_.channel);
        transport_->addPeer(BROADCAST_MAC, config_.channel, false);
        transport_->addPeer(hubMac_, config_.channel, config_.useEncryption);
        paired_ = true;
        started_ = true;
        return true;
    }

    // No valid saved pairing
    if (config_.nodeId == 0u) {
        config_.nodeId = proto::deriveNodeIdFromMac(localMac_);
    }
    if (config_.channel == 0u) {
        config_.channel = config_.minChannel;
    }
    transport_->setChannel(config_.channel);
    transport_->addPeer(BROADCAST_MAC, config_.channel, false);
    started_ = true;

    if (config_.pairOnBegin) {
        pairNow();
    }
    return true;
}

void Engine::end() {
    ScopedLock guard(this);
    if (started_ && transport_) {
        transport_->end();
    }
    started_ = false;
    paired_ = false;
    waitingPairResp_ = false;
    waitingDataAck_ = false;
    waitingPollResp_ = false;
    waitingCmdAck_ = false;
    waitingPeerResp_ = false;
}

void Engine::update() {
    ScopedLock guard(this);
    if (!started_ || !transport_) {
        return;
    }
    if (config_.role == ROLE_HUB) {
        const uint8_t liveCh = transport_->getChannel();
        if (liveCh >= 1u && liveCh != config_.channel) {
            config_.channel = liveCh;
            transport_->addPeer(BROADCAST_MAC, config_.channel, false);
        }
    }
    transport_->poll();
    if (config_.role == ROLE_HUB) {
        pumpMailboxInFlight();
    }
}

void Engine::clearPairing() {
    ScopedLock guard(this);
    paired_ = false;
    consecutiveFailures_ = 0;
    lastKnownChannel_ = 0;
    memset(hubMac_, 0, sizeof(hubMac_));
    if (storage_) {
        storage_->clearRtc();
        storage_->clearFlash();
    }
}

bool Engine::pairNow() {
    ScopedLock guard(this);
    if (!started_ || !transport_) {
        return false;
    }
    if (config_.role == ROLE_HUB) {
        paired_ = true;
        return true;
    }

    uint8_t minCh = config_.minChannel;
    uint8_t maxCh = config_.maxChannel;
    if (minCh < 1u) minCh = 1u;
    if (maxCh < minCh) maxCh = minCh;

    const bool canScan = transport_->supportsChannelScan();
    const uint8_t passes = canScan ? (config_.maxPairPasses > 0 ? config_.maxPairPasses : 1u) : 1u;

    uint8_t payload[proto::PAIR_REQ_LEN];
    payload[0] = static_cast<uint8_t>(config_.role);
    payload[1] = config_.capabilities;
    proto::writeU32LE(payload + 2, config_.wakeIntervalMs);
    proto::copyFixedName(payload + 6, config_.nodeName);

    for (uint8_t pass = 0; pass < passes; ++pass) {
        // Build ordered channel list for this pass (max 16 channels)
        uint8_t channels[20];
        size_t chCount = 0;

        if (!canScan) {
            channels[chCount++] = config_.channel;
        } else {
            if (pass == 0 && lastKnownChannel_ >= minCh && lastKnownChannel_ <= maxCh) {
                pushUniqueChannel(channels, chCount, sizeof(channels), minCh, maxCh, lastKnownChannel_);
            }
            if (config_.prioritizeCommonWifiChannels) {
                pushUniqueChannel(channels, chCount, sizeof(channels), minCh, maxCh, 1u);
                pushUniqueChannel(channels, chCount, sizeof(channels), minCh, maxCh, 6u);
                pushUniqueChannel(channels, chCount, sizeof(channels), minCh, maxCh, 11u);
            }
            for (uint8_t ch = minCh; ch <= maxCh && chCount < sizeof(channels); ++ch) {
                pushUniqueChannel(channels, chCount, sizeof(channels), minCh, maxCh, ch);
            }
        }

        for (size_t i = 0; i < chCount; ++i) {
            const uint8_t ch = channels[i];
            transport_->setChannel(ch);

            waitingPairResp_ = true;
            pairRespReceived_ = false;
            pairRespPendingCount_ = 0;
            mailboxCmdArrived_ = false;
            mailboxMorePending_ = true;
            ++stats_.pairAttempts;

            const uint16_t seq = nextSeq();
            const uint8_t flags = static_cast<uint8_t>(
                proto::FLAG_IS_BROADCAST | (isSleepy() ? proto::FLAG_SLEEPY_NODE : 0u));

            sendFrame(BROADCAST_MAC,
                      proto::PKT_PAIR_REQ,
                      flags,
                      config_.nodeId,
                      APN_HUB_NODE_ID,
                      seq,
                      payload,
                      sizeof(payload));

            const uint32_t startMs = hal::millis();
            while (!pairRespReceived_ && (hal::millis() - startMs) < config_.pairChannelDwellMs) {
                update();
                if (pairRespReceived_) {
                    break;
                }
                hal::yield();
            }

            if (pairRespReceived_) {
                waitingPairResp_ = false;
                paired_ = true;
                consecutiveFailures_ = 0;
                lastKnownChannel_ = config_.channel;
                ++stats_.pairSuccesses;

                transport_->setChannel(config_.channel);
                transport_->addPeer(BROADCAST_MAC, config_.channel, false);
                transport_->addPeer(hubMac_, config_.channel, config_.useEncryption);
                persistState(config_.persistToFlash);

                if (pairedCb_) {
                    pairedCb_(config_.nodeId, hubMac_, config_.channel);
                }

                if (pairRespPendingCount_ > 0) {
                    listenForMailbox(config_.mailboxListenWindowMs);
                }
                return true;
            }
        }
    }

    waitingPairResp_ = false;
    return false;
}

bool Engine::sendData(const void* data, size_t len, bool requireAck) {
    ScopedLock guard(this);
    if (!started_ || !transport_ || len > APN_MAX_PAYLOAD_SIZE) {
        return false;
    }

    if (config_.role == ROLE_HUB) {
        // Hub broadcasts data to all listening nodes
        const uint16_t seq = nextSeq();
        return sendFrame(BROADCAST_MAC,
                         proto::PKT_DATA,
                         proto::FLAG_IS_BROADCAST,
                         config_.nodeId,
                         APN_BROADCAST_NODE_ID,
                         seq,
                         data,
                         len);
    }

    if (!paired_) {
        if (!pairNow()) {
            ++stats_.txFailures;
            return false;
        }
    }

    if (sendDataOnce(data, len, requireAck)) {
        return true;
    }

    // Check if we should auto re-pair (e.g., Hub changed WiFi channel while node slept)
    if (config_.autoRePairOnSendFail && consecutiveFailures_ >= config_.rePairAfterFailures) {
        paired_ = false;
        if (pairNow()) {
            if (sendDataOnce(data, len, requireAck)) {
                return true;
            }
        }
    }

    ++stats_.txFailures;
    return false;
}

bool Engine::sendDataOnce(const void* data, size_t len, bool requireAck) {
    const uint16_t seq = nextSeq();
    const uint8_t flags = static_cast<uint8_t>(
        (requireAck ? proto::FLAG_ACK_REQUESTED : 0u) |
        (isSleepy() ? proto::FLAG_SLEEPY_NODE : 0u));

    const uint8_t attempts = requireAck ? static_cast<uint8_t>(1u + config_.maxRetries) : 1u;

    for (uint8_t attempt = 0; attempt < attempts; ++attempt) {
        if (attempt > 0) {
            ++stats_.txRetries;
        }

        waitingDataAck_ = requireAck;
        waitingDataSeq_ = seq;
        dataAckReceived_ = false;
        dataAckHasPendingCmd_ = false;
        mailboxCmdArrived_ = false;
        mailboxMorePending_ = true;

        const bool txOk = sendFrame(hubMac_,
                                    proto::PKT_DATA,
                                    flags,
                                    config_.nodeId,
                                    APN_HUB_NODE_ID,
                                    seq,
                                    data,
                                    len);

        if (!requireAck) {
            waitingDataAck_ = false;
            if (txOk) {
                persistState(false);
            }
            return txOk;
        }

        const uint32_t startMs = hal::millis();
        while (!dataAckReceived_ && (hal::millis() - startMs) < config_.ackTimeoutMs) {
            update();
            if (dataAckReceived_) {
                break;
            }
            hal::yield();
        }

        waitingDataAck_ = false;

        if (dataAckReceived_) {
            consecutiveFailures_ = 0;
            persistState(false);
            if (dataAckHasPendingCmd_) {
                listenForMailbox(config_.mailboxListenWindowMs);
            }
            return true;
        }
    }

    if (consecutiveFailures_ < 255u) {
        ++consecutiveFailures_;
    }
    persistState(false);
    return false;
}

bool Engine::sendText(const char* text, bool requireAck) {
    if (!text) {
        return sendData(nullptr, 0, requireAck);
    }
    const size_t len = strlen(text);
    if (len > APN_MAX_PAYLOAD_SIZE) {
        return false;
    }
    return sendData(text, len, requireAck);
}

bool Engine::sendTelemetry(const Telemetry& telemetry, bool requireAck) {
    return sendData(telemetry.data(), telemetry.size(), requireAck);
}

bool Engine::checkInbox() {
    ScopedLock guard(this);
    if (!started_ || !transport_ || config_.role == ROLE_HUB) {
        return false;
    }
    if (!paired_ && !pairNow()) {
        return false;
    }

    const uint8_t attempts = static_cast<uint8_t>(1u + config_.maxRetries);
    for (uint8_t attempt = 0; attempt < attempts; ++attempt) {
        if (attempt > 0) {
            ++stats_.txRetries;
        }
        const uint16_t seq = nextSeq();
        waitingPollResp_ = true;
        waitingPollSeq_ = seq;
        pollRespReceived_ = false;
        pollRespPendingCount_ = 0;
        mailboxCmdArrived_ = false;
        mailboxMorePending_ = true;

        const uint8_t flags = static_cast<uint8_t>(
            proto::FLAG_ACK_REQUESTED | (isSleepy() ? proto::FLAG_SLEEPY_NODE : 0u));

        sendFrame(hubMac_,
                  proto::PKT_POLL,
                  flags,
                  config_.nodeId,
                  APN_HUB_NODE_ID,
                  seq,
                  nullptr,
                  0);

        const uint32_t startMs = hal::millis();
        while (!pollRespReceived_ && (hal::millis() - startMs) < config_.ackTimeoutMs) {
            update();
            if (pollRespReceived_) {
                break;
            }
            hal::yield();
        }

        waitingPollResp_ = false;
        if (pollRespReceived_) {
            consecutiveFailures_ = 0;
            persistState(false);
            if (pollRespPendingCount_ > 0) {
                listenForMailbox(config_.mailboxListenWindowMs);
            }
            return true;
        }
    }

    if (consecutiveFailures_ < 255u) {
        ++consecutiveFailures_;
    }
    persistState(false);

    if (config_.autoRePairOnSendFail && consecutiveFailures_ >= config_.rePairAfterFailures) {
        paired_ = false;
        if (pairNow()) {
            return true;
        }
    }
    return false;
}

bool Engine::deepSleep(uint32_t durationMs) {
    ScopedLock guard(this);
    if (!started_ || sleepPrevented_ || config_.role == ROLE_HUB) {
        return false;
    }
    persistState(false);
    if (transport_) {
        transport_->end();
    }
    started_ = false;
    hal::deepSleep(durationMs);
    return true;
}

DeliveryStatus Engine::sendCommand(uint16_t targetNodeId,
                                   uint8_t commandId,
                                   const void* payload,
                                   size_t len,
                                   bool queueIfAsleep) {
    ScopedLock guard(this);
    if (!started_ || !transport_) {
        return FAILED_NOT_PAIRED;
    }
    if (len > APN_MAX_PAYLOAD_SIZE - 1u) {
        return FAILED_PAYLOAD_TOO_LARGE;
    }

    if (config_.role == ROLE_HUB) {
        if (targetNodeId == config_.nodeId) {
            // Local self-command on Hub
            if (cmdCb_) {
                PacketInfo info;
                info.srcId = config_.nodeId;
                info.dstId = config_.nodeId;
                memcpy(info.srcMac, localMac_, 6);
                strncpy(info.srcName, config_.nodeName, APN_MAX_NODE_NAME_LEN - 1);
                cmdCb_(info, commandId, static_cast<const uint8_t*>(payload), len);
            }
            return DELIVERED_NOW;
        }

        if (targetNodeId == APN_BROADCAST_NODE_ID) {
            uint8_t buf[APN_MAX_PAYLOAD_SIZE];
            buf[0] = commandId;
            if (len > 0 && payload) {
                memcpy(buf + 1, payload, len);
            }
            const bool ok = sendFrame(BROADCAST_MAC,
                                      proto::PKT_CMD,
                                      proto::FLAG_IS_BROADCAST,
                                      config_.nodeId,
                                      APN_BROADCAST_NODE_ID,
                                      nextSeq(),
                                      buf,
                                      1u + len);
            return ok ? DELIVERED_NOW : FAILED_TX_ERROR;
        }

        NodeInfo* node = findNodeMutable(targetNodeId);
        if (node && !node->sleepy) {
            uint8_t ackStatus = DELIVERED_NOW;
            if (sendCmdWaitAck(node->mac,
                               config_.nodeId,
                               targetNodeId,
                               proto::FLAG_ACK_REQUESTED,
                               commandId,
                               payload,
                               len,
                               config_.ackTimeoutMs,
                               config_.maxRetries,
                               ackStatus)) {
                return DELIVERED_NOW;
            }
            if (!queueIfAsleep) {
                return FAILED_UNREACHABLE;
            }
            return enqueueMailbox(targetNodeId, config_.nodeId, commandId, payload, len);
        }

        // Sleepy or currently unknown node: queue into Mailbox if allowed
        if (!queueIfAsleep) {
            return FAILED_UNREACHABLE;
        }
        return enqueueMailbox(targetNodeId, config_.nodeId, commandId, payload, len);
    }

    // Node -> Hub or Node -> Node
    if (!paired_ && !pairNow()) {
        return FAILED_NOT_PAIRED;
    }

    if (targetNodeId == APN_HUB_NODE_ID) {
        uint8_t ackStatus = DELIVERED_NOW;
        if (sendCmdWaitAck(hubMac_,
                           config_.nodeId,
                           APN_HUB_NODE_ID,
                           proto::FLAG_ACK_REQUESTED,
                           commandId,
                           payload,
                           len,
                           config_.ackTimeoutMs,
                           config_.maxRetries,
                           ackStatus)) {
            return DELIVERED_NOW;
        }
        return FAILED_UNREACHABLE;
    }

    // Try direct unicast if target is known non-sleepy peer in cache
    if (targetNodeId != APN_BROADCAST_NODE_ID) {
        const PeerCacheEntry* cached = findCachedPeerById(targetNodeId);
        if (cached && !cached->sleepy) {
            transport_->addPeer(cached->mac, config_.channel, config_.useEncryption);
            uint8_t ackStatus = DELIVERED_NOW;
            if (sendCmdWaitAck(cached->mac,
                               config_.nodeId,
                               targetNodeId,
                               proto::FLAG_ACK_REQUESTED,
                               commandId,
                               payload,
                               len,
                               config_.ackTimeoutMs,
                               1u,
                               ackStatus)) {
                return DELIVERED_NOW;
            }
        }
    }

    // Route through Hub (handles always-on remote nodes, broadcasts, and sleeping nodes via Mailbox)
    uint8_t ackStatus = FAILED_UNREACHABLE;
    const uint16_t routedTimeout = static_cast<uint16_t>(config_.ackTimeoutMs * 2u + 15u);
    const uint8_t flags = static_cast<uint8_t>(
        proto::FLAG_ACK_REQUESTED | proto::FLAG_ROUTED_VIA_HUB |
        (targetNodeId == APN_BROADCAST_NODE_ID ? proto::FLAG_IS_BROADCAST : 0u));

    if (sendCmdWaitAck(hubMac_,
                       config_.nodeId,
                       targetNodeId,
                       flags,
                       commandId,
                       payload,
                       len,
                       routedTimeout,
                       config_.maxRetries,
                       ackStatus)) {
        return static_cast<DeliveryStatus>(ackStatus);
    }
    return FAILED_UNREACHABLE;
}

DeliveryStatus Engine::sendCommand(const char* targetName,
                                   uint8_t commandId,
                                   const void* payload,
                                   size_t len,
                                   bool queueIfAsleep) {
    ScopedLock guard(this);
    if (!started_ || !transport_ || !targetName || !targetName[0]) {
        return FAILED_UNREACHABLE;
    }

    if (config_.role == ROLE_HUB) {
        const NodeInfo* node = findNodeByName(targetName);
        if (!node) {
            return FAILED_UNREACHABLE;
        }
        return sendCommand(node->nodeId, commandId, payload, len, queueIfAsleep);
    }

    if (!paired_ && !pairNow()) {
        return FAILED_NOT_PAIRED;
    }

    const PeerCacheEntry* cached = findCachedPeerByName(targetName);
    if (cached) {
        return sendCommand(cached->nodeId, commandId, payload, len, queueIfAsleep);
    }

    PeerCacheEntry resolved;
    if (!queryPeerFromHub(0u, targetName, resolved)) {
        return FAILED_UNREACHABLE;
    }
    return sendCommand(resolved.nodeId, commandId, payload, len, queueIfAsleep);
}

bool Engine::sendCmdWaitAck(const uint8_t dstMac[6],
                            uint16_t srcId,
                            uint16_t dstId,
                            uint8_t flags,
                            uint8_t commandId,
                            const void* payload,
                            size_t len,
                            uint16_t timeoutMs,
                            uint8_t maxRetries,
                            uint8_t& outAckStatus) {
    if (len > APN_MAX_PAYLOAD_SIZE - 1u) {
        return false;
    }
    uint8_t buf[APN_MAX_PAYLOAD_SIZE];
    buf[0] = commandId;
    if (len > 0 && payload) {
        memcpy(buf + 1, payload, len);
    }

    transport_->addPeer(dstMac, config_.channel, config_.useEncryption);

    const uint16_t seq = nextSeq();
    const uint8_t attempts = static_cast<uint8_t>(1u + maxRetries);

    for (uint8_t attempt = 0; attempt < attempts; ++attempt) {
        if (attempt > 0) {
            ++stats_.txRetries;
        }

        waitingCmdAck_ = true;
        waitingCmdSeq_ = seq;
        waitingCmdId_ = commandId;
        cmdAckReceived_ = false;
        cmdAckStatus_ = FAILED_UNREACHABLE;

        sendFrame(dstMac,
                  proto::PKT_CMD,
                  flags,
                  srcId,
                  dstId,
                  seq,
                  buf,
                  1u + len);

        const uint32_t startMs = hal::millis();
        while (!cmdAckReceived_ && (hal::millis() - startMs) < timeoutMs) {
            update();
            if (cmdAckReceived_) {
                break;
            }
            hal::yield();
        }

        waitingCmdAck_ = false;
        if (cmdAckReceived_) {
            outAckStatus = cmdAckStatus_;
            return true;
        }
    }

    return false;
}

bool Engine::queryPeerFromHub(uint16_t targetNodeId, const char* targetName, PeerCacheEntry& out) {
    uint8_t req[proto::PEER_REQ_LEN];
    proto::writeU16LE(req, targetNodeId);
    proto::copyFixedName(req + 2, targetName);

    const uint16_t seq = nextSeq();
    waitingPeerResp_ = true;
    waitingPeerSeq_ = seq;
    peerRespReceived_ = false;
    memset(&peerRespResult_, 0, sizeof(peerRespResult_));

    sendFrame(hubMac_,
              proto::PKT_PEER_REQ,
              proto::FLAG_ACK_REQUESTED,
              config_.nodeId,
              APN_HUB_NODE_ID,
              seq,
              req,
              sizeof(req));

    const uint32_t startMs = hal::millis();
    while (!peerRespReceived_ && (hal::millis() - startMs) < config_.ackTimeoutMs) {
        update();
        if (peerRespReceived_) {
            break;
        }
        hal::yield();
    }

    waitingPeerResp_ = false;
    if (peerRespReceived_ && peerRespResult_.inUse) {
        out = peerRespResult_;
        cachePeer(out.nodeId, out.mac, out.name, out.sleepy);
        return true;
    }
    return false;
}

void Engine::listenForMailbox(uint16_t initialWindowMs) {
    if (mailboxCmdArrived_ && !mailboxMorePending_) {
        return;
    }

    uint32_t deadlineMs = hal::millis() + initialWindowMs;
    while (static_cast<int32_t>(deadlineMs - hal::millis()) > 0) {
        mailboxCmdArrived_ = false;
        update();
        if (mailboxCmdArrived_) {
            if (!mailboxMorePending_) {
                update();
                break;
            }
            deadlineMs = hal::millis() + initialWindowMs;
        }
        hal::yield();
    }
}

void Engine::setSleepOverrideMs(uint32_t ms) {
    ScopedLock guard(this);
    sleepOverrideMs_ = ms;
    persistState(config_.persistToFlash);
}

void Engine::persistState(bool saveFlash) {
    if (!storage_ || config_.role == ROLE_HUB || !paired_) {
        return;
    }
    PersistedPairingState state;
    state.networkId = config_.networkId;
    state.assignedNodeId = config_.nodeId;
    memcpy(state.hubMac, hubMac_, 6);
    state.channel = config_.channel;
    state.lastKnownChannel = (lastKnownChannel_ != 0u) ? lastKnownChannel_ : config_.channel;
    state.consecutiveFailures = consecutiveFailures_;
    state.txSeq = txSeq_;
    state.sleepOverrideMs = sleepOverrideMs_;
    state.updateCrc();

    storage_->saveRtc(state);
    if (saveFlash) {
        storage_->saveFlash(state);
    }
}

uint16_t Engine::nextSeq() {
    uint16_t s = txSeq_++;
    if (txSeq_ == 0u) {
        txSeq_ = 1u;
    }
    if (s == 0u) {
        s = txSeq_++;
    }
    return s;
}

bool Engine::sendFrame(const uint8_t dstMac[6],
                       uint8_t type,
                       uint8_t flags,
                       uint16_t srcId,
                       uint16_t dstId,
                       uint16_t seq,
                       const void* payload,
                       size_t payloadLen) {
    if (!transport_ || payloadLen > APN_MAX_PAYLOAD_SIZE) {
        return false;
    }

    proto::FrameHeader hdr;
    hdr.networkId = config_.networkId;
    hdr.type = type;
    hdr.flags = flags;
    hdr.srcId = srcId;
    hdr.dstId = dstId;
    hdr.seq = seq;
    hdr.payloadLen = static_cast<uint8_t>(payloadLen);

    uint8_t frameBuf[APN_MAX_FRAME_SIZE];
    const size_t frameLen = proto::encodeFrame(
        frameBuf, sizeof(frameBuf), hdr, static_cast<const uint8_t*>(payload));
    if (frameLen == 0u) {
        return false;
    }

    const bool ok = transport_->send(dstMac, frameBuf, frameLen, false);
    if (ok) {
        ++stats_.txPackets;
    }
    return ok;
}

void Engine::onTransportRx(void* ctx,
                           const uint8_t srcMac[6],
                           const uint8_t* data,
                           size_t len,
                           int8_t rssi) {
    Engine* self = static_cast<Engine*>(ctx);
    if (self) {
        self->handleFrame(srcMac, data, len, rssi);
    }
}

void Engine::handleFrame(const uint8_t srcMac[6],
                         const uint8_t* data,
                         size_t len,
                         int8_t rssi) {
    if (!started_) {
        return;
    }

    // Ignore loopback frames from our own MAC
    if (memcmp(srcMac, localMac_, 6) == 0) {
        return;
    }

    proto::FrameHeader hdr;
    const uint8_t* payload = nullptr;
    if (!proto::decodeFrame(data, len, hdr, payload)) {
        ++stats_.rxDroppedCrc;
        return;
    }

    if (hdr.networkId != config_.networkId) {
        return;
    }

    ++stats_.rxPackets;

    switch (hdr.type) {
        case proto::PKT_PAIR_REQ:
            handlePairReq(srcMac, hdr, payload, rssi);
            break;
        case proto::PKT_PAIR_RESP:
            handlePairResp(srcMac, hdr, payload);
            break;
        case proto::PKT_DATA:
            handleData(srcMac, hdr, payload, rssi);
            break;
        case proto::PKT_DATA_ACK:
            handleDataAck(srcMac, hdr);
            break;
        case proto::PKT_CMD:
            handleCmd(srcMac, hdr, payload, rssi);
            break;
        case proto::PKT_CMD_ACK:
            handleCmdAck(srcMac, hdr, payload);
            break;
        case proto::PKT_POLL:
            handlePoll(srcMac, hdr, rssi);
            break;
        case proto::PKT_POLL_RESP:
            handlePollResp(srcMac, hdr, payload);
            break;
        case proto::PKT_PEER_REQ:
            handlePeerReq(srcMac, hdr, payload);
            break;
        case proto::PKT_PEER_RESP:
            handlePeerResp(hdr, payload);
            break;
        default:
            break;
    }
}

void Engine::handlePairReq(const uint8_t srcMac[6],
                           const proto::FrameHeader& hdr,
                           const uint8_t* payload,
                           int8_t rssi) {
    if (config_.role != ROLE_HUB || !payload || hdr.payloadLen < proto::PAIR_REQ_LEN) {
        return;
    }

    const uint8_t role = payload[0];
    const uint8_t capabilities = payload[1];
    const uint32_t wakeIntervalMs = proto::readU32LE(payload + 2);
    char nodeName[APN_MAX_NODE_NAME_LEN];
    proto::readFixedName(nodeName, payload + 6);

    const bool sleepy = (role == ROLE_SLEEPY_NODE) || ((hdr.flags & proto::FLAG_SLEEPY_NODE) != 0);
    NodeInfo* node = upsertNode(srcMac,
                                hdr.srcId,
                                nodeName,
                                sleepy,
                                capabilities,
                                wakeIntervalMs,
                                rssi);
    if (!node) {
        return;
    }

    transport_->addPeer(srcMac, config_.channel, config_.useEncryption);

    const uint8_t pending = countMailboxInternal(node->nodeId);

    uint8_t resp[proto::PAIR_RESP_LEN];
    resp[0] = config_.channel;
    proto::writeU16LE(resp + 1, node->nodeId);
    resp[3] = pending;
    proto::copyFixedName(resp + 4, config_.nodeName);

    const uint8_t respFlags = (pending > 0u) ? proto::FLAG_HAS_PENDING_CMD : 0u;
    sendFrame(srcMac,
              proto::PKT_PAIR_RESP,
              respFlags,
              config_.nodeId,
              node->nodeId,
              hdr.seq,
              resp,
              sizeof(resp));

    if (peerEventCb_) {
        peerEventCb_(*node);
    }

    if (pending > 0u) {
        flushNextMailboxFor(node->nodeId);
    }
}

void Engine::handlePairResp(const uint8_t srcMac[6],
                            const proto::FrameHeader& hdr,
                            const uint8_t* payload) {
    if (config_.role == ROLE_HUB || !waitingPairResp_ || !payload || hdr.payloadLen < proto::PAIR_RESP_LEN) {
        return;
    }

    const uint8_t hubCh = payload[0];
    const uint16_t assignedId = proto::readU16LE(payload + 1);
    const uint8_t pendingCount = payload[3];
    char hubName[APN_MAX_NODE_NAME_LEN];
    proto::readFixedName(hubName, payload + 4);

    if (hubCh == 0u || assignedId == 0u) {
        return;
    }

    memcpy(hubMac_, srcMac, 6);
    config_.channel = hubCh;
    config_.nodeId = assignedId;
    pairRespPendingCount_ = pendingCount;
    pairRespReceived_ = true;

    cachePeer(hdr.srcId, srcMac, hubName, false);
}

void Engine::handleData(const uint8_t srcMac[6],
                        const proto::FrameHeader& hdr,
                        const uint8_t* payload,
                        int8_t rssi) {
    if (config_.role == ROLE_HUB) {
        const bool sleepy = (hdr.flags & proto::FLAG_SLEEPY_NODE) != 0;
        NodeInfo* node = findNodeByMacMutable(srcMac);
        if (!node) {
            node = upsertNode(srcMac, hdr.srcId, nullptr, sleepy, 0, 0, rssi);
        } else {
            node->lastRssi = rssi;
            node->lastSeenMs = hal::millis();
            node->sleepy = sleepy;
        }

        if (!node) {
            return;
        }

        transport_->addPeer(srcMac, config_.channel, config_.useEncryption);

        const bool isDup = node->hasLastDataSeq && (node->lastDataSeq == hdr.seq);
        node->lastDataSeq = hdr.seq;
        node->hasLastDataSeq = true;

        if (!isDup && config_.enableUplinkQueue) {
            enqueueUplink(*node, srcMac, hdr.seq, rssi, payload, hdr.payloadLen);
        }

        if (config_.ackBeforeCallback) {
            const uint8_t pending = countMailboxInternal(node->nodeId);
            if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0) {
                const uint8_t ackFlags = (pending > 0u) ? proto::FLAG_HAS_PENDING_CMD : 0u;
                sendFrame(srcMac,
                          proto::PKT_DATA_ACK,
                          ackFlags,
                          config_.nodeId,
                          node->nodeId,
                          hdr.seq,
                          nullptr,
                          0);
            }
            if (pending > 0u) {
                flushNextMailboxFor(node->nodeId);
            }
            if (!isDup) {
                if (dataCb_) {
                    PacketInfo info;
                    info.srcId = node->nodeId;
                    info.dstId = hdr.dstId;
                    info.seq = hdr.seq;
                    memcpy(info.srcMac, srcMac, 6);
                    info.rssi = rssi;
                    info.isBroadcast = (hdr.flags & proto::FLAG_IS_BROADCAST) != 0;
                    info.wasQueued = false;
                    info.isSleepyNode = node->sleepy;
                    strncpy(info.srcName, node->name, APN_MAX_NODE_NAME_LEN - 1);
                    dataCb_(info, payload, hdr.payloadLen);
                }
            } else {
                ++stats_.rxDroppedDup;
            }
            return;
        }

        if (!isDup) {
            if (dataCb_) {
                PacketInfo info;
                info.srcId = node->nodeId;
                info.dstId = hdr.dstId;
                info.seq = hdr.seq;
                memcpy(info.srcMac, srcMac, 6);
                info.rssi = rssi;
                info.isBroadcast = (hdr.flags & proto::FLAG_IS_BROADCAST) != 0;
                info.wasQueued = false;
                info.isSleepyNode = node->sleepy;
                strncpy(info.srcName, node->name, APN_MAX_NODE_NAME_LEN - 1);
                dataCb_(info, payload, hdr.payloadLen);
            }
        } else {
            ++stats_.rxDroppedDup;
        }

        const uint8_t pending = countMailboxInternal(node->nodeId);

        if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0) {
            const uint8_t ackFlags = (pending > 0u) ? proto::FLAG_HAS_PENDING_CMD : 0u;
            sendFrame(srcMac,
                      proto::PKT_DATA_ACK,
                      ackFlags,
                      config_.nodeId,
                      node->nodeId,
                      hdr.seq,
                      nullptr,
                      0);
        }

        if (pending > 0u) {
            flushNextMailboxFor(node->nodeId);
        }
        return;
    }

    // Non-Hub node receiving broadcast DATA
    if (hdr.dstId == config_.nodeId || hdr.dstId == APN_BROADCAST_NODE_ID) {
        if (dataCb_) {
            PacketInfo info;
            info.srcId = hdr.srcId;
            info.dstId = hdr.dstId;
            info.seq = hdr.seq;
            memcpy(info.srcMac, srcMac, 6);
            info.rssi = rssi;
            info.isBroadcast = (hdr.flags & proto::FLAG_IS_BROADCAST) != 0;
            dataCb_(info, payload, hdr.payloadLen);
        }
    }
}

void Engine::handleDataAck(const uint8_t srcMac[6], const proto::FrameHeader& hdr) {
    (void)srcMac;
    if (waitingDataAck_ && hdr.seq == waitingDataSeq_) {
        dataAckReceived_ = true;
        dataAckHasPendingCmd_ = (hdr.flags & proto::FLAG_HAS_PENDING_CMD) != 0;
    }
}

void Engine::handleCmd(const uint8_t srcMac[6],
                       const proto::FrameHeader& hdr,
                       const uint8_t* payload,
                       int8_t rssi) {
    if (!payload || hdr.payloadLen < 1u) {
        return;
    }

    const uint8_t commandId = payload[0];
    const uint8_t* cmdPayload = (hdr.payloadLen > 1u) ? (payload + 1) : nullptr;
    const size_t cmdLen = static_cast<size_t>(hdr.payloadLen - 1u);

    if (config_.role == ROLE_HUB) {
        NodeInfo* srcNode = findNodeByMacMutable(srcMac);
        if (!srcNode) {
            const bool sleepy = (hdr.flags & proto::FLAG_SLEEPY_NODE) != 0;
            srcNode = upsertNode(srcMac, hdr.srcId, nullptr, sleepy, 0, 0, rssi);
        } else {
            srcNode->lastRssi = rssi;
            srcNode->lastSeenMs = hal::millis();
        }
        if (srcNode) {
            transport_->addPeer(srcMac, config_.channel, config_.useEncryption);
        }

        // Duplicate check for commands sent to or through Hub
        uint8_t cachedStatus = DELIVERED_NOW;
        if (isDuplicateCmd(hdr.srcId, hdr.seq, &cachedStatus)) {
            ++stats_.rxDroppedDup;
            if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0) {
                uint8_t ack[proto::CMD_ACK_LEN] = {commandId, cachedStatus};
                sendFrame(srcMac,
                          proto::PKT_CMD_ACK,
                          0,
                          config_.nodeId,
                          hdr.srcId,
                          hdr.seq,
                          ack,
                          sizeof(ack));
            }
            return;
        }

        // Case 1: Command addressed to Hub itself
        if (hdr.dstId == config_.nodeId) {
            recordRecentCmd(hdr.srcId, hdr.seq, DELIVERED_NOW);
            if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0) {
                uint8_t ack[proto::CMD_ACK_LEN] = {commandId, DELIVERED_NOW};
                sendFrame(srcMac,
                          proto::PKT_CMD_ACK,
                          0,
                          config_.nodeId,
                          hdr.srcId,
                          hdr.seq,
                          ack,
                          sizeof(ack));
            }
            if (cmdCb_) {
                PacketInfo info;
                info.srcId = srcNode ? srcNode->nodeId : hdr.srcId;
                info.dstId = hdr.dstId;
                info.seq = hdr.seq;
                memcpy(info.srcMac, srcMac, 6);
                info.rssi = rssi;
                info.isSleepyNode = srcNode ? srcNode->sleepy : false;
                if (srcNode) {
                    strncpy(info.srcName, srcNode->name, APN_MAX_NODE_NAME_LEN - 1);
                }
                cmdCb_(info, commandId, cmdPayload, cmdLen);
            }
            return;
        }

        // Case 2: Broadcast command routed via Hub
        if (hdr.dstId == APN_BROADCAST_NODE_ID) {
            recordRecentCmd(hdr.srcId, hdr.seq, DELIVERED_NOW);
            if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0) {
                uint8_t ack[proto::CMD_ACK_LEN] = {commandId, DELIVERED_NOW};
                sendFrame(srcMac,
                          proto::PKT_CMD_ACK,
                          0,
                          config_.nodeId,
                          hdr.srcId,
                          hdr.seq,
                          ack,
                          sizeof(ack));
            }
            sendFrame(BROADCAST_MAC,
                      proto::PKT_CMD,
                      proto::FLAG_IS_BROADCAST | proto::FLAG_ROUTED_VIA_HUB,
                      hdr.srcId,
                      APN_BROADCAST_NODE_ID,
                      nextSeq(),
                      payload,
                      hdr.payloadLen);
            return;
        }

        // Case 3: Routed Node A -> Node B via Hub
        if (routingInProgress_) {
            return;
        }

        DeliveryStatus status = FAILED_UNREACHABLE;
        NodeInfo* dstNode = findNodeMutable(hdr.dstId);
        if (dstNode && !dstNode->sleepy) {
            routingInProgress_ = true;
            uint8_t fwdAckStatus = DELIVERED_NOW;
            const uint16_t fwdTimeout = (config_.ackTimeoutMs < 25u) ? config_.ackTimeoutMs : 25u;
            const bool delivered = sendCmdWaitAck(dstNode->mac,
                                                  hdr.srcId,
                                                  hdr.dstId,
                                                  proto::FLAG_ACK_REQUESTED | proto::FLAG_ROUTED_VIA_HUB,
                                                  commandId,
                                                  cmdPayload,
                                                  cmdLen,
                                                  fwdTimeout,
                                                  0u,
                                                  fwdAckStatus);
            routingInProgress_ = false;
            if (delivered) {
                status = DELIVERED_NOW;
            } else {
                status = enqueueMailbox(hdr.dstId, hdr.srcId, commandId, cmdPayload, cmdLen);
            }
        } else {
            status = enqueueMailbox(hdr.dstId, hdr.srcId, commandId, cmdPayload, cmdLen);
        }

        recordRecentCmd(hdr.srcId, hdr.seq, static_cast<uint8_t>(status));

        if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0) {
            uint8_t ack[proto::CMD_ACK_LEN] = {commandId, static_cast<uint8_t>(status)};
            sendFrame(srcMac,
                      proto::PKT_CMD_ACK,
                      0,
                      config_.nodeId,
                      hdr.srcId,
                      hdr.seq,
                      ack,
                      sizeof(ack));
        }
        return;
    }

    // Non-Hub node receiving CMD
    if (hdr.dstId != config_.nodeId && hdr.dstId != APN_BROADCAST_NODE_ID) {
        return;
    }

    const bool isDup = isDuplicateCmd(hdr.srcId, hdr.seq, nullptr);
    if (!isDup) {
        recordRecentCmd(hdr.srcId, hdr.seq, DELIVERED_NOW);
    } else {
        ++stats_.rxDroppedDup;
    }

    if ((hdr.flags & proto::FLAG_WAS_QUEUED) != 0) {
        mailboxCmdArrived_ = true;
        mailboxMorePending_ = (hdr.flags & proto::FLAG_HAS_PENDING_CMD) != 0;
    }

    if ((hdr.flags & proto::FLAG_ACK_REQUESTED) != 0 && hdr.dstId != APN_BROADCAST_NODE_ID) {
        uint8_t ack[proto::CMD_ACK_LEN] = {commandId, DELIVERED_NOW};
        sendFrame(srcMac,
                  proto::PKT_CMD_ACK,
                  0,
                  config_.nodeId,
                  hdr.srcId,
                  hdr.seq,
                  ack,
                  sizeof(ack));
    }

    if (!isDup && cmdCb_) {
        PacketInfo info;
        info.srcId = hdr.srcId;
        info.dstId = hdr.dstId;
        info.seq = hdr.seq;
        memcpy(info.srcMac, srcMac, 6);
        info.rssi = rssi;
        info.isBroadcast = (hdr.flags & proto::FLAG_IS_BROADCAST) != 0;
        info.wasQueued = (hdr.flags & proto::FLAG_WAS_QUEUED) != 0;
        const PeerCacheEntry* peer = findCachedPeerById(hdr.srcId);
        if (peer) {
            strncpy(info.srcName, peer->name, APN_MAX_NODE_NAME_LEN - 1);
        }
        cmdCb_(info, commandId, cmdPayload, cmdLen);
    }
}

void Engine::handleCmdAck(const uint8_t srcMac[6],
                          const proto::FrameHeader& hdr,
                          const uint8_t* payload) {
    (void)srcMac;
    if (!payload || hdr.payloadLen < proto::CMD_ACK_LEN) {
        return;
    }

    const uint8_t cmdId = payload[0];
    const uint8_t status = payload[1];

    if (waitingCmdAck_ && hdr.seq == waitingCmdSeq_ && cmdId == waitingCmdId_) {
        cmdAckReceived_ = true;
        cmdAckStatus_ = status;
    }

    if (config_.role == ROLE_HUB) {
        for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
            if (mailbox_[i].inUse &&
                mailboxFlight_[i].inFlight &&
                mailbox_[i].targetNodeId == hdr.srcId &&
                mailboxFlight_[i].seq == hdr.seq) {
                mailbox_[i].inUse = false;
                mailboxFlight_[i].inFlight = false;
                ++stats_.mailboxDelivered;
                flushNextMailboxFor(hdr.srcId);
                break;
            }
        }
    }
}

void Engine::handlePoll(const uint8_t srcMac[6], const proto::FrameHeader& hdr, int8_t rssi) {
    if (config_.role != ROLE_HUB) {
        return;
    }
    const bool sleepy = (hdr.flags & proto::FLAG_SLEEPY_NODE) != 0;
    NodeInfo* node = findNodeByMacMutable(srcMac);
    if (!node) {
        node = upsertNode(srcMac, hdr.srcId, nullptr, sleepy, 0, 0, rssi);
    } else {
        node->lastRssi = rssi;
        node->lastSeenMs = hal::millis();
    }
    if (!node) {
        return;
    }
    transport_->addPeer(srcMac, config_.channel, config_.useEncryption);

    const uint8_t pending = countMailboxInternal(node->nodeId);
    const uint8_t resp[proto::POLL_RESP_LEN] = {pending};
    const uint8_t flags = (pending > 0u) ? proto::FLAG_HAS_PENDING_CMD : 0u;
    sendFrame(srcMac,
              proto::PKT_POLL_RESP,
              flags,
              config_.nodeId,
              node->nodeId,
              hdr.seq,
              resp,
              sizeof(resp));

    if (pending > 0u) {
        flushNextMailboxFor(node->nodeId);
    }
}

void Engine::handlePollResp(const uint8_t srcMac[6],
                            const proto::FrameHeader& hdr,
                            const uint8_t* payload) {
    (void)srcMac;
    if (waitingPollResp_ && hdr.seq == waitingPollSeq_) {
        pollRespReceived_ = true;
        if (payload && hdr.payloadLen >= proto::POLL_RESP_LEN) {
            pollRespPendingCount_ = payload[0];
        } else {
            pollRespPendingCount_ = (hdr.flags & proto::FLAG_HAS_PENDING_CMD) ? 1u : 0u;
        }
    }
}

void Engine::handlePeerReq(const uint8_t srcMac[6],
                           const proto::FrameHeader& hdr,
                           const uint8_t* payload) {
    if (config_.role != ROLE_HUB || !payload || hdr.payloadLen < proto::PEER_REQ_LEN) {
        return;
    }

    const uint16_t targetId = proto::readU16LE(payload);
    char targetName[APN_MAX_NODE_NAME_LEN];
    proto::readFixedName(targetName, payload + 2);

    const NodeInfo* found = nullptr;
    if (targetId != 0u) {
        found = findNodeById(targetId);
    } else if (targetName[0] != '\0') {
        found = findNodeByName(targetName);
    }

    uint8_t resp[proto::PEER_RESP_LEN];
    memset(resp, 0, sizeof(resp));
    if (found) {
        resp[0] = 1u;
        resp[1] = found->sleepy ? 1u : 0u;
        proto::writeU16LE(resp + 2, found->nodeId);
        memcpy(resp + 4, found->mac, 6);
    }

    transport_->addPeer(srcMac, config_.channel, config_.useEncryption);
    sendFrame(srcMac,
              proto::PKT_PEER_RESP,
              0,
              config_.nodeId,
              hdr.srcId,
              hdr.seq,
              resp,
              sizeof(resp));
}

void Engine::handlePeerResp(const proto::FrameHeader& hdr, const uint8_t* payload) {
    if (!waitingPeerResp_ || hdr.seq != waitingPeerSeq_ || !payload || hdr.payloadLen < proto::PEER_RESP_LEN) {
        return;
    }
    peerRespReceived_ = true;
    if (payload[0] != 0u) {
        peerRespResult_.inUse = true;
        peerRespResult_.sleepy = (payload[1] != 0u);
        peerRespResult_.nodeId = proto::readU16LE(payload + 2);
        memcpy(peerRespResult_.mac, payload + 4, 6);
    } else {
        peerRespResult_.inUse = false;
    }
}

NodeInfo* Engine::upsertNode(const uint8_t mac[6],
                             uint16_t requestedId,
                             const char* name,
                             bool sleepy,
                             uint8_t capabilities,
                             uint32_t wakeIntervalMs,
                             int8_t rssi) {
    NodeInfo* existing = findNodeByMacMutable(mac);
    if (existing) {
        if (name && name[0] != '\0') {
            strncpy(existing->name, name, APN_MAX_NODE_NAME_LEN - 1);
            existing->name[APN_MAX_NODE_NAME_LEN - 1] = '\0';
        }
        existing->sleepy = sleepy;
        if (capabilities != 0u) {
            existing->capabilities = capabilities;
        }
        if (wakeIntervalMs != 0u) {
            existing->wakeIntervalMs = wakeIntervalMs;
        }
        existing->lastRssi = rssi;
        existing->lastSeenMs = hal::millis();
        return existing;
    }

    // Resolve unique nodeId
    uint16_t assignedId = requestedId;
    if (assignedId == 0u || assignedId == config_.nodeId || assignedId == APN_BROADCAST_NODE_ID ||
        findNodeMutable(assignedId) != nullptr) {
        assignedId = 2u;
        while (assignedId == config_.nodeId || findNodeMutable(assignedId) != nullptr) {
            ++assignedId;
            if (assignedId == APN_BROADCAST_NODE_ID) {
                assignedId = 2u;
                break;
            }
        }
    }

    // Find free slot or evict oldest node
    NodeInfo* slot = nullptr;
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (!nodes_[i].inUse) {
            slot = &nodes_[i];
            break;
        }
    }
    if (!slot) {
        size_t oldestIdx = 0;
        uint32_t oldestAge = 0;
        const uint32_t now = hal::millis();
        for (size_t i = 0; i < APN_MAX_NODES; ++i) {
            const uint32_t age = now - nodes_[i].lastSeenMs;
            if (age >= oldestAge) {
                oldestAge = age;
                oldestIdx = i;
            }
        }
        slot = &nodes_[oldestIdx];
    }

    *slot = NodeInfo();
    slot->inUse = true;
    slot->nodeId = assignedId;
    memcpy(slot->mac, mac, 6);
    if (name && name[0] != '\0') {
        strncpy(slot->name, name, APN_MAX_NODE_NAME_LEN - 1);
        slot->name[APN_MAX_NODE_NAME_LEN - 1] = '\0';
    }
    slot->sleepy = sleepy;
    slot->capabilities = capabilities;
    slot->lastRssi = rssi;
    slot->wakeIntervalMs = wakeIntervalMs;
    slot->lastSeenMs = hal::millis();
    return slot;
}

NodeInfo* Engine::findNodeMutable(uint16_t nodeId) {
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse && nodes_[i].nodeId == nodeId) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

NodeInfo* Engine::findNodeByMacMutable(const uint8_t mac[6]) {
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse && memcmp(nodes_[i].mac, mac, 6) == 0) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

NodeInfo* Engine::findNodeByNameMutable(const char* name) {
    if (!name || !name[0]) {
        return nullptr;
    }
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse && equalsFixedName(nodes_[i].name, name)) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

size_t Engine::nodeCount() const {
    ScopedLock guard(this);
    size_t count = 0;
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse) {
            ++count;
        }
    }
    return count;
}

const NodeInfo* Engine::getNodeByIndex(size_t index) const {
    ScopedLock guard(this);
    size_t seen = 0;
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse) {
            if (seen == index) {
                return &nodes_[i];
            }
            ++seen;
        }
    }
    return nullptr;
}

const NodeInfo* Engine::findNodeById(uint16_t nodeId) const {
    ScopedLock guard(this);
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse && nodes_[i].nodeId == nodeId) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

const NodeInfo* Engine::findNodeByName(const char* name) const {
    ScopedLock guard(this);
    if (!name || !name[0]) {
        return nullptr;
    }
    for (size_t i = 0; i < APN_MAX_NODES; ++i) {
        if (nodes_[i].inUse && equalsFixedName(nodes_[i].name, name)) {
            return &nodes_[i];
        }
    }
    return nullptr;
}

DeliveryStatus Engine::enqueueMailbox(uint16_t targetNodeId,
                                      uint16_t srcNodeId,
                                      uint8_t commandId,
                                      const void* payload,
                                      size_t len) {
    if (len > APN_MAX_CMD_QUEUE_PAYLOAD) {
        return FAILED_PAYLOAD_TOO_LARGE;
    }

    // Coalesce/overwrite existing un-sent command with same (targetNodeId, commandId)
    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (mailbox_[i].inUse &&
            !mailboxFlight_[i].inFlight &&
            mailbox_[i].targetNodeId == targetNodeId &&
            mailbox_[i].commandId == commandId) {
            mailbox_[i].srcNodeId = srcNodeId;
            mailbox_[i].payloadLen = static_cast<uint8_t>(len);
            if (len > 0 && payload) {
                memcpy(mailbox_[i].payload, payload, len);
            }
            mailbox_[i].createdMs = hal::millis();
            return QUEUED_FOR_WAKE;
        }
    }

    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (!mailbox_[i].inUse) {
            mailbox_[i] = MailboxEntry();
            mailbox_[i].inUse = true;
            mailbox_[i].targetNodeId = targetNodeId;
            mailbox_[i].srcNodeId = srcNodeId;
            mailbox_[i].commandId = commandId;
            mailbox_[i].payloadLen = static_cast<uint8_t>(len);
            if (len > 0 && payload) {
                memcpy(mailbox_[i].payload, payload, len);
            }
            mailbox_[i].createdMs = hal::millis();
            mailboxFlight_[i].inFlight = false;
            ++stats_.mailboxQueued;
            return QUEUED_FOR_WAKE;
        }
    }

    return FAILED_QUEUE_FULL;
}

uint8_t Engine::countMailboxInternal(uint16_t targetNodeId) const {
    uint8_t count = 0;
    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (mailbox_[i].inUse && (targetNodeId == 0u || mailbox_[i].targetNodeId == targetNodeId)) {
            ++count;
        }
    }
    return count;
}

size_t Engine::pendingMailboxCount(uint16_t targetNodeId) const {
    ScopedLock guard(this);
    return countMailboxInternal(targetNodeId);
}

void Engine::clearMailboxFor(uint16_t targetNodeId) {
    ScopedLock guard(this);
    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (mailbox_[i].inUse && (targetNodeId == 0u || mailbox_[i].targetNodeId == targetNodeId)) {
            mailbox_[i].inUse = false;
            mailboxFlight_[i].inFlight = false;
        }
    }
}

void Engine::setUplinkQueueEnabled(bool enabled) {
    ScopedLock guard(this);
    config_.enableUplinkQueue = enabled;
}

void Engine::enqueueUplink(const NodeInfo& node,
                           const uint8_t srcMac[6],
                           uint16_t seq,
                           int8_t rssi,
                           const uint8_t* payload,
                           size_t len) {
#if APN_UPLINK_QUEUE_SIZE > 0
    if (uplinkCount_ >= APN_UPLINK_QUEUE_SIZE) {
        // Evict oldest buffered packet so newest telemetry is preserved
        uplinkTail_ = (uplinkTail_ + 1u) % APN_UPLINK_QUEUE_SIZE;
        --uplinkCount_;
        ++stats_.uplinkDropped;
    }

    UplinkPacket& slot = uplinkQueue_[uplinkHead_];
    slot = UplinkPacket();
    slot.nodeId = node.nodeId;
    slot.seq = seq;
    slot.rssi = rssi;
    slot.isSleepy = node.sleepy;
    slot.receivedMs = hal::millis();
    memcpy(slot.srcMac, srcMac, 6);
    strncpy(slot.nodeName, node.name, APN_MAX_NODE_NAME_LEN - 1);
    const size_t copyLen = (len > APN_UPLINK_PAYLOAD_MAX) ? APN_UPLINK_PAYLOAD_MAX : len;
    slot.payloadLen = static_cast<uint8_t>(copyLen);
    if (copyLen > 0 && payload) {
        memcpy(slot.payload, payload, copyLen);
    }

    uplinkHead_ = (uplinkHead_ + 1u) % APN_UPLINK_QUEUE_SIZE;
    ++uplinkCount_;
    ++stats_.uplinkQueued;
#else
    (void)node;
    (void)srcMac;
    (void)seq;
    (void)rssi;
    (void)payload;
    (void)len;
#endif
}

size_t Engine::uplinkCount() const {
    ScopedLock guard(this);
#if APN_UPLINK_QUEUE_SIZE > 0
    return uplinkCount_;
#else
    return 0;
#endif
}

bool Engine::peekUplink(UplinkPacket& out) const {
    ScopedLock guard(this);
#if APN_UPLINK_QUEUE_SIZE > 0
    if (uplinkCount_ == 0u) {
        return false;
    }
    out = uplinkQueue_[uplinkTail_];
    return true;
#else
    (void)out;
    return false;
#endif
}

bool Engine::popUplink(UplinkPacket& out) {
    ScopedLock guard(this);
#if APN_UPLINK_QUEUE_SIZE > 0
    if (uplinkCount_ == 0u) {
        return false;
    }
    out = uplinkQueue_[uplinkTail_];
    uplinkTail_ = (uplinkTail_ + 1u) % APN_UPLINK_QUEUE_SIZE;
    --uplinkCount_;
    return true;
#else
    (void)out;
    return false;
#endif
}

bool Engine::dropUplink() {
    ScopedLock guard(this);
#if APN_UPLINK_QUEUE_SIZE > 0
    if (uplinkCount_ == 0u) {
        return false;
    }
    uplinkTail_ = (uplinkTail_ + 1u) % APN_UPLINK_QUEUE_SIZE;
    --uplinkCount_;
    return true;
#else
    return false;
#endif
}

void Engine::clearUplink() {
    ScopedLock guard(this);
#if APN_UPLINK_QUEUE_SIZE > 0
    uplinkHead_ = 0;
    uplinkTail_ = 0;
    uplinkCount_ = 0;
#endif
}

bool Engine::isHaMetricDiscovered(uint16_t nodeId, uint8_t metricBit) const {
    ScopedLock guard(this);
    if (metricBit >= 32u) return true;
    const NodeInfo* n = findNodeById(nodeId);
    if (!n) return false;
    return (n->haDiscoveredMask & (1UL << metricBit)) != 0UL;
}

void Engine::markHaMetricDiscovered(uint16_t nodeId, uint8_t metricBit) {
    ScopedLock guard(this);
    if (metricBit >= 32u) return;
    NodeInfo* n = findNodeMutable(nodeId);
    if (!n) return;
    n->haDiscoveredMask |= (1UL << metricBit);
}

void Engine::flushNextMailboxFor(uint16_t targetNodeId) {
    NodeInfo* node = findNodeMutable(targetNodeId);
    if (!node) {
        return;
    }

    // If an item for this node is already in-flight, wait for its ACK/timeout
    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (mailbox_[i].inUse && mailboxFlight_[i].inFlight && mailbox_[i].targetNodeId == targetNodeId) {
            return;
        }
    }

    // Pick oldest pending entry for targetNodeId
    int bestIdx = -1;
    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (mailbox_[i].inUse && mailbox_[i].targetNodeId == targetNodeId) {
            if (bestIdx < 0 ||
                static_cast<int32_t>(mailbox_[i].createdMs - mailbox_[bestIdx].createdMs) < 0) {
                bestIdx = static_cast<int>(i);
            }
        }
    }

    if (bestIdx < 0) {
        return;
    }

    const uint8_t remaining = countMailboxInternal(targetNodeId);
    const bool moreAfterThis = remaining > 1u;

    uint8_t buf[1u + APN_MAX_CMD_QUEUE_PAYLOAD];
    buf[0] = mailbox_[bestIdx].commandId;
    if (mailbox_[bestIdx].payloadLen > 0u) {
        memcpy(buf + 1, mailbox_[bestIdx].payload, mailbox_[bestIdx].payloadLen);
    }

    const uint16_t seq = nextSeq();
    const uint8_t flags = static_cast<uint8_t>(
        proto::FLAG_ACK_REQUESTED | proto::FLAG_WAS_QUEUED |
        (moreAfterThis ? proto::FLAG_HAS_PENDING_CMD : 0u));

    mailboxFlight_[bestIdx].inFlight = true;
    mailboxFlight_[bestIdx].seq = seq;
    mailboxFlight_[bestIdx].sentMs = hal::millis();
    mailboxFlight_[bestIdx].retries = 0;

    transport_->addPeer(node->mac, config_.channel, config_.useEncryption);
    sendFrame(node->mac,
              proto::PKT_CMD,
              flags,
              mailbox_[bestIdx].srcNodeId,
              targetNodeId,
              seq,
              buf,
              1u + mailbox_[bestIdx].payloadLen);
}

void Engine::pumpMailboxInFlight() {
    const uint32_t now = hal::millis();

    for (size_t i = 0; i < APN_MAILBOX_SIZE; ++i) {
        if (!mailbox_[i].inUse) {
            continue;
        }

        if (config_.mailboxItemStaleMs > 0u && !mailboxFlight_[i].inFlight &&
            (now - mailbox_[i].createdMs) >= config_.mailboxItemStaleMs) {
            mailbox_[i].inUse = false;
            continue;
        }

        if (!mailboxFlight_[i].inFlight) {
            continue;
        }

        if ((now - mailboxFlight_[i].sentMs) >= config_.ackTimeoutMs) {
            if (mailboxFlight_[i].retries < 2u) {
                NodeInfo* node = findNodeMutable(mailbox_[i].targetNodeId);
                if (!node) {
                    mailboxFlight_[i].inFlight = false;
                    continue;
                }
                ++mailboxFlight_[i].retries;
                mailboxFlight_[i].sentMs = now;
                ++stats_.txRetries;

                const bool more = countMailboxInternal(mailbox_[i].targetNodeId) > 1u;
                uint8_t buf[1u + APN_MAX_CMD_QUEUE_PAYLOAD];
                buf[0] = mailbox_[i].commandId;
                if (mailbox_[i].payloadLen > 0u) {
                    memcpy(buf + 1, mailbox_[i].payload, mailbox_[i].payloadLen);
                }

                const uint8_t flags = static_cast<uint8_t>(
                    proto::FLAG_ACK_REQUESTED | proto::FLAG_WAS_QUEUED |
                    (more ? proto::FLAG_HAS_PENDING_CMD : 0u));

                sendFrame(node->mac,
                          proto::PKT_CMD,
                          flags,
                          mailbox_[i].srcNodeId,
                          mailbox_[i].targetNodeId,
                          mailboxFlight_[i].seq,
                          buf,
                          1u + mailbox_[i].payloadLen);
            } else {
                // Node likely went back to sleep; keep entry queued for next wake
                mailboxFlight_[i].inFlight = false;
            }
        }
    }
}

void Engine::cachePeer(uint16_t nodeId, const uint8_t mac[6], const char* name, bool sleepy) {
    for (size_t i = 0; i < APN_PEER_CACHE_SIZE; ++i) {
        if (peerCache_[i].inUse && peerCache_[i].nodeId == nodeId) {
            memcpy(peerCache_[i].mac, mac, 6);
            if (name && name[0] != '\0') {
                strncpy(peerCache_[i].name, name, APN_MAX_NODE_NAME_LEN - 1);
                peerCache_[i].name[APN_MAX_NODE_NAME_LEN - 1] = '\0';
            }
            peerCache_[i].sleepy = sleepy;
            peerCache_[i].updatedMs = hal::millis();
            return;
        }
    }

    size_t targetIdx = 0;
    uint32_t oldestAge = 0;
    const uint32_t now = hal::millis();
    bool foundFree = false;
    for (size_t i = 0; i < APN_PEER_CACHE_SIZE; ++i) {
        if (!peerCache_[i].inUse) {
            targetIdx = i;
            foundFree = true;
            break;
        }
        const uint32_t age = now - peerCache_[i].updatedMs;
        if (age >= oldestAge) {
            oldestAge = age;
            targetIdx = i;
        }
    }
    (void)foundFree;

    peerCache_[targetIdx].inUse = true;
    peerCache_[targetIdx].nodeId = nodeId;
    memcpy(peerCache_[targetIdx].mac, mac, 6);
    memset(peerCache_[targetIdx].name, 0, APN_MAX_NODE_NAME_LEN);
    if (name && name[0] != '\0') {
        strncpy(peerCache_[targetIdx].name, name, APN_MAX_NODE_NAME_LEN - 1);
    }
    peerCache_[targetIdx].sleepy = sleepy;
    peerCache_[targetIdx].updatedMs = now;
}

const Engine::PeerCacheEntry* Engine::findCachedPeerById(uint16_t nodeId) const {
    for (size_t i = 0; i < APN_PEER_CACHE_SIZE; ++i) {
        if (peerCache_[i].inUse && peerCache_[i].nodeId == nodeId) {
            return &peerCache_[i];
        }
    }
    return nullptr;
}

const Engine::PeerCacheEntry* Engine::findCachedPeerByName(const char* name) const {
    if (!name || !name[0]) {
        return nullptr;
    }
    for (size_t i = 0; i < APN_PEER_CACHE_SIZE; ++i) {
        if (peerCache_[i].inUse && equalsFixedName(peerCache_[i].name, name)) {
            return &peerCache_[i];
        }
    }
    return nullptr;
}

bool Engine::isDuplicateCmd(uint16_t srcId, uint16_t seq, uint8_t* outAckStatus) const {
    for (size_t i = 0; i < 4; ++i) {
        if (recentCmds_[i].inUse && recentCmds_[i].srcId == srcId && recentCmds_[i].lastSeq == seq) {
            if (outAckStatus) {
                *outAckStatus = recentCmds_[i].lastAckStatus;
            }
            return true;
        }
    }
    return false;
}

void Engine::recordRecentCmd(uint16_t srcId, uint16_t seq, uint8_t ackStatus) {
    const uint32_t now = hal::millis();
    for (size_t i = 0; i < 4; ++i) {
        if (recentCmds_[i].inUse && recentCmds_[i].srcId == srcId) {
            recentCmds_[i].lastSeq = seq;
            recentCmds_[i].lastAckStatus = ackStatus;
            recentCmds_[i].updatedMs = now;
            return;
        }
    }

    size_t targetIdx = 0;
    uint32_t oldestAge = 0;
    for (size_t i = 0; i < 4; ++i) {
        if (!recentCmds_[i].inUse) {
            targetIdx = i;
            break;
        }
        const uint32_t age = now - recentCmds_[i].updatedMs;
        if (age >= oldestAge) {
            oldestAge = age;
            targetIdx = i;
        }
    }
    recentCmds_[targetIdx].inUse = true;
    recentCmds_[targetIdx].srcId = srcId;
    recentCmds_[targetIdx].lastSeq = seq;
    recentCmds_[targetIdx].lastAckStatus = ackStatus;
    recentCmds_[targetIdx].updatedMs = now;
}

void Engine::getLocalMac(uint8_t outMac[6]) const {
    memcpy(outMac, localMac_, 6);
}

void Engine::getHubMac(uint8_t outMac[6]) const {
    memcpy(outMac, hubMac_, 6);
}

}  // namespace apn
