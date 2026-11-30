#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

static uint32_t g_simMillis = 1000;
uint32_t apnHostMillis() { return g_simMillis; }
void apnHostYield() { ++g_simMillis; }
void apnHostDelayMs(uint32_t ms) { g_simMillis += ms; }
void apnHostDeepSleep(uint32_t ms) { g_simMillis += ms; }

#define APN_NO_PLATFORM_TRANSPORT

#include "AutoPairingNetwork.h"

namespace {

struct VirtualBus;

class VirtualRadio : public apn::ITransport {
public:
    VirtualRadio(VirtualBus* bus, const uint8_t mac[6])
        : bus_(bus), channel_(1), active_(false), dropNextAck_(false), dropAllTx_(false), txCount_(0) {
        memcpy(mac_, mac, 6);
    }

    bool begin(const apn::Config& cfg) override {
        channel_ = cfg.channel;
        active_ = true;
        return true;
    }

    void end() override { active_ = false; }

    bool setChannel(uint8_t channel) override {
        channel_ = channel;
        return true;
    }

    uint8_t getChannel() const override { return channel_; }

    void getLocalMac(uint8_t outMac[6]) const override { memcpy(outMac, mac_, 6); }

    bool addPeer(const uint8_t mac[6], uint8_t channel, bool encrypt) override {
        (void)mac;
        (void)channel;
        (void)encrypt;
        return true;
    }

    bool send(const uint8_t dstMac[6], const uint8_t* data, size_t len, bool waitTxAck = false) override;
    void poll() override;

    void injectRaw(const uint8_t srcMac[6], const uint8_t* data, size_t len, int8_t rssi) {
        if (!active_) return;
        deliverRx(srcMac, data, len, rssi);
    }

    const uint8_t* mac() const { return mac_; }
    bool isActive() const { return active_; }
    void setDropNextAck(bool v) { dropNextAck_ = v; }
    void setDropAllTx(bool v) { dropAllTx_ = v; }
    uint32_t txCount() const { return txCount_; }
    void resetTxCount() { txCount_ = 0; }

private:
    VirtualBus* bus_;
    uint8_t mac_[6];
    uint8_t channel_;
    bool active_;
    bool dropNextAck_;
    bool dropAllTx_;
    uint32_t txCount_;
    friend struct VirtualBus;
};

struct QueuedFrame {
    uint8_t srcMac[6];
    uint8_t dstMac[6];
    uint8_t channel;
    std::vector<uint8_t> bytes;
};

struct VirtualBus {
    std::vector<VirtualRadio*> radios;
    std::vector<QueuedFrame> queue;
    std::vector<apn::Engine*> engines;

    void attach(VirtualRadio* r, apn::Engine* e = nullptr) {
        radios.push_back(r);
        if (e) engines.push_back(e);
    }

    void pumpAll(int rounds = 3) {
        for (int r = 0; r < rounds; ++r) {
            for (size_t i = 0; i < engines.size(); ++i) {
                engines[i]->update();
            }
        }
    }
};

static bool isBroadcast(const uint8_t mac[6]) {
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0xFFu) return false;
    }
    return true;
}

bool VirtualRadio::send(const uint8_t dstMac[6], const uint8_t* data, size_t len, bool waitTxAck) {
    (void)waitTxAck;
    if (!active_ || !bus_) return false;
    ++txCount_;

    if (dropAllTx_) {
        return true;
    }
    if (dropNextAck_ && len >= APN_HEADER_SIZE && data[4] == apn::proto::PKT_DATA_ACK) {
        dropNextAck_ = false;
        return true;
    }

    QueuedFrame f;
    memcpy(f.srcMac, mac_, 6);
    memcpy(f.dstMac, dstMac, 6);
    f.channel = channel_;
    f.bytes.assign(data, data + len);
    bus_->queue.push_back(f);

    // Let receivers on matching channel immediately process in realistic order when polled
    for (size_t i = 0; i < bus_->radios.size(); ++i) {
        VirtualRadio* target = bus_->radios[i];
        if (!target->isActive() || target == this) continue;
        if (target->getChannel() != channel_) continue;
        if (isBroadcast(dstMac) || memcmp(target->mac(), dstMac, 6) == 0) {
            target->poll();
        }
    }
    return true;
}

void VirtualRadio::poll() {
    if (!active_ || !bus_) return;
    std::vector<QueuedFrame> mine;
    std::vector<QueuedFrame> remaining;
    for (size_t i = 0; i < bus_->queue.size(); ++i) {
        const QueuedFrame& f = bus_->queue[i];
        const bool forMe = isBroadcast(f.dstMac) || memcmp(f.dstMac, mac_, 6) == 0;
        if (forMe && f.channel == channel_ && memcmp(f.srcMac, mac_, 6) != 0) {
            mine.push_back(f);
        } else {
            remaining.push_back(f);
        }
    }
    bus_->queue.swap(remaining);
    for (size_t i = 0; i < mine.size(); ++i) {
        injectRaw(mine[i].srcMac, mine[i].bytes.data(), mine[i].bytes.size(), -48);
    }
}

struct SensorPayload {
    float temp;
    uint16_t mv;
};

static apn::Config makeHubCfg(const char* netName, uint8_t channel, const char* hubName) {
    apn::Config cfg;
    cfg.role = apn::ROLE_HUB;
    cfg.nodeId = APN_HUB_NODE_ID;
    cfg.channel = channel;
    cfg.setNetworkName(netName);
    cfg.setNodeName(hubName);
    cfg.ackTimeoutMs = 20;
    return cfg;
}

static apn::Config makeNodeCfg(const char* netName, const char* nodeName, bool sleepy) {
    apn::Config cfg;
    cfg.role = sleepy ? apn::ROLE_SLEEPY_NODE : apn::ROLE_NODE;
    cfg.setNetworkName(netName);
    cfg.setNodeName(nodeName);
    cfg.pairChannelDwellMs = 15;
    cfg.ackTimeoutMs = 20;
    cfg.mailboxListenWindowMs = 20;
    cfg.rePairAfterFailures = 2;
    return cfg;
}

void testAutoPairingAndNetworkIsolation() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t nodeMac[6] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x02};
    const uint8_t otherMac[6] = {0x10, 0x00, 0x00, 0x00, 0x00, 0x03};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio nodeRadio(&bus, nodeMac);
    VirtualRadio otherRadio(&bus, otherMac);

    apn::Engine hub, node, other;
    bus.attach(&hubRadio, &hub);
    bus.attach(&nodeRadio, &node);
    bus.attach(&otherRadio, &other);

    assert(hub.begin(makeHubCfg("house-net", 9, "hub-main"), &hubRadio));
    assert(node.begin(makeNodeCfg("house-net", "temp-1", false), &nodeRadio));
    assert(other.begin(makeNodeCfg("wrong-net", "stranger", false), &otherRadio));

    assert(node.isPaired());
    assert(node.getChannel() == 9);
    assert(!other.isPaired());
    assert(hub.nodeCount() == 1);
    assert(hub.findNodeByName("temp-1") != nullptr);
    std::printf("PASS: testAutoPairingAndNetworkIsolation\n");
}

void testHubCollection30NodesAndDuplicateSuppression() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x20, 0x00, 0x00, 0x00, 0x00, 0x01};
    VirtualRadio hubRadio(&bus, hubMac);
    apn::Engine hub;
    bus.attach(&hubRadio, &hub);

    int rxCount = 0;
    float lastTemp = 0.0f;
    hub.onData([&](const apn::PacketInfo& info, const uint8_t* data, size_t len) {
        (void)info;
        SensorPayload p;
        assert(apn::unpack(data, len, p));
        lastTemp = p.temp;
        ++rxCount;
    });
    assert(hub.begin(makeHubCfg("big-farm", 6, "farm-hub"), &hubRadio));

    // 30 distinct nodes sending data to 1 Hub (exceeds ESP32 20-peer hardware limit & tests Registry)
    for (int i = 0; i < 30; ++i) {
        uint8_t mac[6] = {0x20, 0x00, 0x00, 0x01, 0x00, static_cast<uint8_t>(i + 1)};
        VirtualRadio r(&bus, mac);
        apn::Engine n;
        bus.radios.push_back(&r);
        char name[16];
        std::snprintf(name, sizeof(name), "sensor-%d", i);
        assert(n.begin(makeNodeCfg("big-farm", name, false), &r));
        assert(n.isPaired());

        SensorPayload p = {20.0f + static_cast<float>(i), static_cast<uint16_t>(3600 + i)};
        assert(n.sendData(p));
        bus.radios.pop_back();
    }
    assert(rxCount == 30);
    assert(hub.nodeCount() == 30);

    // Duplicate retry suppression: drop first DATA_ACK so node retries, Hub must fire onData once!
    const uint8_t dupMac[6] = {0x20, 0x00, 0x00, 0x02, 0x00, 0x01};
    VirtualRadio dupRadio(&bus, dupMac);
    apn::Engine dupNode;
    bus.attach(&dupRadio, &dupNode);
    assert(dupNode.begin(makeNodeCfg("big-farm", "dup-test", false), &dupRadio));

    const int before = rxCount;
    hubRadio.setDropNextAck(true);
    SensorPayload p = {42.5f, 4100};
    assert(dupNode.sendData(p));
    assert(rxCount == before + 1);
    assert(lastTemp > 42.0f && lastTemp < 43.0f);
    assert(hub.getStats().rxDroppedDup >= 1);
    std::printf("PASS: testHubCollection30NodesAndDuplicateSuppression\n");
}

void testDeepSleepWarmWakeAndChannelMigration() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x30, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t nodeMac[6] = {0x30, 0x00, 0x00, 0x00, 0x00, 0x02};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio nodeRadio(&bus, nodeMac);
    apn::MemoryStorage rtcFlashStorage;

    apn::Engine hub, sleepy;
    bus.attach(&hubRadio, &hub);
    bus.attach(&nodeRadio, &sleepy);

    int hubRx = 0;
    hub.onData([&](const apn::PacketInfo& info, const uint8_t* data, size_t len) {
        (void)info;
        (void)data;
        (void)len;
        ++hubRx;
    });

    assert(hub.begin(makeHubCfg("sleep-net", 9, "hub"), &hubRadio));

    // Cold boot: pairs on channel 9, sends data, enters deep sleep
    assert(sleepy.begin(makeNodeCfg("sleep-net", "bat-1", true), &nodeRadio, &rtcFlashStorage));
    assert(sleepy.isPaired());
    assert(sleepy.getChannel() == 9);
    const uint16_t assignedId = sleepy.getNodeId();
    assert(assignedId >= 2);
    SensorPayload p1 = {21.0f, 4000};
    assert(sleepy.sendData(p1));
    assert(sleepy.deepSleep(15000));
    assert(!nodeRadio.isActive());

    // Warm wake from RTC memory: ZERO pairing attempts, 1 TX frame only!
    apn::Engine sleepyWake2;
    bus.engines[1] = &sleepyWake2;
    assert(sleepyWake2.begin(makeNodeCfg("sleep-net", "bat-1", true), &nodeRadio, &rtcFlashStorage));
    assert(sleepyWake2.isPaired());
    assert(sleepyWake2.getChannel() == 9);
    assert(sleepyWake2.getNodeId() == assignedId);
    assert(sleepyWake2.getStats().pairAttempts == 0);
    nodeRadio.resetTxCount();
    SensorPayload p2 = {21.5f, 3990};
    assert(sleepyWake2.sendData(p2));
    assert(nodeRadio.txCount() == 1);
    assert(sleepyWake2.deepSleep(15000));

    // Hub changes WiFi channel from 9 -> 3 while node is asleep
    hub.end();
    assert(hub.begin(makeHubCfg("sleep-net", 3, "hub"), &hubRadio));

    // Wake 3: failure #1 (Hub moved to ch 3)
    apn::Engine sleepyWake3;
    bus.engines[1] = &sleepyWake3;
    assert(sleepyWake3.begin(makeNodeCfg("sleep-net", "bat-1", true), &nodeRadio, &rtcFlashStorage));
    SensorPayload p3 = {22.0f, 3980};
    assert(!sleepyWake3.sendData(p3));
    assert(sleepyWake3.deepSleep(15000));

    // Wake 4: failure #2 hits rePairAfterFailures(2) -> auto-repairs to channel 3 & delivers!
    apn::Engine sleepyWake4;
    bus.engines[1] = &sleepyWake4;
    assert(sleepyWake4.begin(makeNodeCfg("sleep-net", "bat-1", true), &nodeRadio, &rtcFlashStorage));
    assert(sleepyWake4.sendData(p3));
    assert(sleepyWake4.getChannel() == 3);
    assert(hubRx == 3);
    std::printf("PASS: testDeepSleepWarmWakeAndChannelMigration\n");
}

void testSleepyMailboxCoalesceAndPreventSleep() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t nodeMac[6] = {0x40, 0x00, 0x00, 0x00, 0x00, 0x02};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio nodeRadio(&bus, nodeMac);
    apn::MemoryStorage storage;

    apn::Engine hub, sleepy;
    bus.attach(&hubRadio, &hub);
    bus.attach(&nodeRadio, &sleepy);

    assert(hub.begin(makeHubCfg("mbox-net", 4, "hub"), &hubRadio));
    assert(sleepy.begin(makeNodeCfg("mbox-net", "sleepy-oled", true), &nodeRadio, &storage));
    const uint16_t nodeId = sleepy.getNodeId();
    assert(sleepy.deepSleep(10000));

    // While node sleeps, Hub sends rapid OLED toggles (0 -> 1) + interval command
    uint8_t offVal = 0;
    uint8_t onVal = 1;
    uint32_t interval = 30000;
    assert(hub.sendCommand("sleepy-oled", 1, offVal) == apn::QUEUED_FOR_WAKE);
    assert(hub.sendCommand("sleepy-oled", 1, onVal) == apn::QUEUED_FOR_WAKE);  // coalesced!
    assert(hub.sendCommand(nodeId, 3, interval) == apn::QUEUED_FOR_WAKE);
    assert(hub.pendingMailboxCount(nodeId) == 2);  // only 2 entries because cmd 1 coalesced!

    // Node wakes, registers onCommand, calls sendData()
    apn::Engine wakeNode;
    bus.engines[1] = &wakeNode;
    bool gotOledOn = false;
    uint32_t gotInterval = 0;
    int cmdCount = 0;
    wakeNode.onCommand([&](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        assert(info.wasQueued);
        ++cmdCount;
        if (cmdId == 1 && len == 1) {
            gotOledOn = (payload[0] == 1);
            if (gotOledOn) {
                wakeNode.preventSleep();
            }
        } else if (cmdId == 3) {
            assert(apn::unpack(payload, len, gotInterval));
        }
    });

    assert(wakeNode.begin(makeNodeCfg("mbox-net", "sleepy-oled", true), &nodeRadio, &storage));
    SensorPayload p = {19.5f, 4050};
    assert(wakeNode.sendData(p));
    bus.pumpAll(3);

    assert(cmdCount == 2);
    assert(gotOledOn == true);
    assert(gotInterval == 30000);
    assert(hub.pendingMailboxCount(nodeId) == 0);
    // Sleep is prevented while OLED is ON!
    assert(wakeNode.isSleepPrevented());
    assert(!wakeNode.deepSleep(10000));

    // Now Hub turns OLED OFF immediately (node is awake) -> allowSleep works
    wakeNode.onCommand([&](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        (void)info;
        if (cmdId == 1 && len == 1 && payload[0] == 0) {
            wakeNode.allowSleep();
        }
    });
    assert(hub.sendCommand(nodeId, 1, offVal) == apn::QUEUED_FOR_WAKE);
    assert(wakeNode.checkInbox());
    assert(!wakeNode.isSleepPrevented());
    assert(wakeNode.deepSleep(10000));
    std::printf("PASS: testSleepyMailboxCoalesceAndPreventSleep\n");
}

void testRemoteOledAndNodeToNodeRouting() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x50, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t oledMac[6] = {0x50, 0x00, 0x00, 0x00, 0x00, 0x02};
    const uint8_t btnMac[6] = {0x50, 0x00, 0x00, 0x00, 0x00, 0x03};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio oledRadio(&bus, oledMac);
    VirtualRadio btnRadio(&bus, btnMac);

    apn::Engine hub, oled, btn;
    bus.attach(&hubRadio, &hub);
    bus.attach(&oledRadio, &oled);
    bus.attach(&btnRadio, &btn);

    bool oledPower = false;
    uint16_t lastCmdSrc = 0;
    oled.onCommand([&](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        if (cmdId == 1 && len == 1) {
            oledPower = (payload[0] != 0);
            lastCmdSrc = info.srcId;
        }
    });

    assert(hub.begin(makeHubCfg("ctrl-net", 11, "hub"), &hubRadio));
    assert(oled.begin(makeNodeCfg("ctrl-net", "oled-panel", false), &oledRadio));
    assert(btn.begin(makeNodeCfg("ctrl-net", "wall-btn", false), &btnRadio));

    // 1. Hub -> OLED directly
    uint8_t on = 1;
    assert(hub.sendCommand("oled-panel", 1, on) == apn::DELIVERED_NOW);
    assert(oledPower == true);
    assert(lastCmdSrc == APN_HUB_NODE_ID);

    // 2. Button Node -> OLED Node by name (resolved via Hub PEER_REQ + routed/direct)
    uint8_t off = 0;
    assert(btn.sendCommand("oled-panel", 1, off) == apn::DELIVERED_NOW);
    assert(oledPower == false);
    assert(lastCmdSrc == btn.getNodeId());
    std::printf("PASS: testRemoteOledAndNodeToNodeRouting\n");
}

void testCrcRejectionAndCallbackDualTransport() {
    // Verify corrupted CRC16 is dropped cleanly
    uint8_t buf[APN_MAX_FRAME_SIZE];
    apn::proto::FrameHeader hdr;
    hdr.networkId = apn::fnv1a16("crc-net");
    hdr.type = apn::proto::PKT_DATA;
    hdr.flags = 0;
    hdr.srcId = 2;
    hdr.dstId = 1;
    hdr.seq = 7;
    hdr.payloadLen = 4;
    const uint8_t data[4] = {1, 2, 3, 4};
    size_t len = apn::proto::encodeFrame(buf, sizeof(buf), hdr, data);
    assert(len == APN_HEADER_SIZE + 4);

    apn::proto::FrameHeader decoded;
    const uint8_t* payload = nullptr;
    assert(apn::proto::decodeFrame(buf, len, decoded, payload));
    buf[APN_HEADER_SIZE + 1] ^= 0x55u;  // corrupt payload byte
    assert(!apn::proto::decodeFrame(buf, len, decoded, payload));

    // Verify CallbackTransport + DualTransport bridge
    VirtualBus busA, busB;
    const uint8_t hubMacA[6] = {0x60, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t hubMacB[6] = {0x60, 0x00, 0x00, 0x00, 0x00, 0x02};
    const uint8_t nodeMacA[6] = {0x60, 0x00, 0x00, 0x00, 0x00, 0x11};
    const uint8_t nodeMacB[6] = {0x60, 0x00, 0x00, 0x00, 0x00, 0x22};

    VirtualRadio hubA(&busA, hubMacA);
    VirtualRadio hubB(&busB, hubMacB);
    VirtualRadio nA(&busA, nodeMacA);
    apn::DualTransport dual(&hubA, &hubB);

    struct PipeCtx {
        VirtualBus* bus;
        uint8_t mac[6];
    } pipeCtx = {&busB, {0x60, 0x00, 0x00, 0x00, 0x00, 0x22}};

    apn::CallbackTransport cbRadio;
    cbRadio.setContext(&pipeCtx);
    cbRadio.setLocalMac(nodeMacB);
    cbRadio.setSendCallback([](void* user, const uint8_t dst[6], const uint8_t* bytes, size_t n) -> bool {
        PipeCtx* ctx = static_cast<PipeCtx*>(user);
        QueuedFrame f;
        memcpy(f.srcMac, ctx->mac, 6);
        memcpy(f.dstMac, dst, 6);
        f.channel = 1;
        f.bytes.assign(bytes, bytes + n);
        ctx->bus->queue.push_back(f);
        ctx->bus->radios[0]->poll();
        return true;
    });
    cbRadio.setPollCallback([](void* user, apn::CallbackTransport* self) {
        PipeCtx* ctx = static_cast<PipeCtx*>(user);
        std::vector<QueuedFrame> remain;
        for (size_t i = 0; i < ctx->bus->queue.size(); ++i) {
            const QueuedFrame& f = ctx->bus->queue[i];
            if ((isBroadcast(f.dstMac) || memcmp(f.dstMac, ctx->mac, 6) == 0) &&
                memcmp(f.srcMac, ctx->mac, 6) != 0) {
                self->pushIncoming(f.srcMac, f.bytes.data(), f.bytes.size(), -30);
            } else {
                remain.push_back(f);
            }
        }
        ctx->bus->queue.swap(remain);
    });

    apn::Engine hub, nodeEsp, nodeCustom;
    busA.attach(&hubA, &hub);
    busB.attach(&hubB, &hub);
    busA.attach(&nA, &nodeEsp);

    int dualRx = 0;
    hub.onData([&](const apn::PacketInfo& info, const uint8_t* d, size_t l) {
        (void)info;
        (void)d;
        (void)l;
        ++dualRx;
    });

    assert(hub.begin(makeHubCfg("dual-net", 1, "bridge"), &dual));
    assert(nodeEsp.begin(makeNodeCfg("dual-net", "esp-n", false), &nA));
    assert(nodeCustom.begin(makeNodeCfg("dual-net", "lora-n", false), &cbRadio));

    assert(nodeEsp.sendText("hello-esp"));
    assert(nodeCustom.sendText("hello-custom"));
    assert(dualRx == 2);
    std::printf("PASS: testCrcRejectionAndCallbackDualTransport\n");
}

void testPriorityWifiChannelScanAndHubLiveChannelSync() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x70, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t nodeMac[6] = {0x70, 0x00, 0x00, 0x00, 0x00, 0x02};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio nodeRadio(&bus, nodeMac);

    apn::Engine hub, node;
    bus.attach(&hubRadio, &hub);
    bus.attach(&nodeRadio, &node);

    // Hub on common WiFi channel 11
    assert(hub.begin(makeHubCfg("wifi-opt", 11, "gw"), &hubRadio));

    // Brand-new node should discover channel 11 within <= 3 attempts (1, 6, 11 priority)
    assert(node.begin(makeNodeCfg("wifi-opt", "fast-sensor", false), &nodeRadio));
    assert(node.isPaired());
    assert(node.getChannel() == 11);
    assert(node.getStats().pairAttempts <= 3u);

    // Simulate router roaming Hub from channel 11 -> channel 6 dynamically
    hubRadio.setChannel(6);
    hub.update();
    assert(hub.getChannel() == 6);
    std::printf("PASS: testPriorityWifiChannelScanAndHubLiveChannelSync\n");
}

void testUplinkQueueTelemetryJsonInfluxAndHomeAssistant() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x80, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t nodeMac[6] = {0x80, 0x00, 0x00, 0x00, 0x00, 0x02};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio nodeRadio(&bus, nodeMac);

    apn::Engine hub, sensor;
    bus.attach(&hubRadio, &hub);
    bus.attach(&nodeRadio, &sensor);

    apn::Config hubCfg = makeHubCfg("ha-db-net", 6, "gw-hub");
    hubCfg.enableUplinkQueue = true;
    hubCfg.ackBeforeCallback = true;
    assert(hub.begin(hubCfg, &hubRadio));
    assert(sensor.begin(makeNodeCfg("ha-db-net", "greenhouse", true), &nodeRadio));

    apn::Telemetry t;
    assert(t.addTemperature(22.8f));
    assert(t.addHumidity(48.5f));
    assert(t.addBatteryMv(3980));
    assert(t.addMotion(true));
    assert(t.addCustomFloat("ph", 6.85f));
    assert(t.addCustomInt("cnt", 42));
    assert(t.addCustomBool("pump", false));
    assert(t.metricCount() == 7);

    assert(sensor.sendTelemetry(t));
    assert(hub.uplinkCount() == 1);

    apn::UplinkPacket pkt;
    assert(hub.peekUplink(pkt));
    assert(pkt.nodeId == sensor.getNodeId());
    assert(std::strcmp(pkt.nodeName, "greenhouse") == 0);
    assert(pkt.isSleepy == true);

    apn::TelemetryView tv;
    assert(apn::parseTelemetry(pkt.payload, pkt.payloadLen, tv));
    assert(tv.count == 7);
    assert(tv.metrics[0].type == apn::METRIC_TEMPERATURE && tv.metrics[0].floatVal > 22.7f && tv.metrics[0].floatVal < 22.9f);
    assert(tv.metrics[2].type == apn::METRIC_BATTERY_MV && tv.metrics[2].intVal == 3980);
    assert(tv.metrics[3].type == apn::METRIC_MOTION && tv.metrics[3].boolVal == true);
    assert(std::strcmp(tv.metrics[4].key, "ph") == 0 && tv.metrics[4].floatVal > 6.8f);
    assert(std::strcmp(tv.metrics[5].key, "cnt") == 0 && tv.metrics[5].intVal == 42);
    assert(std::strcmp(tv.metrics[6].key, "pump") == 0 && tv.metrics[6].boolVal == false);

    // JSON formatting
    char jsonBuf[512];
    const size_t jsonLen = apn::formatJson(jsonBuf, sizeof(jsonBuf), pkt);
    assert(jsonLen > 0);
    assert(std::strstr(jsonBuf, "\"node\":\"greenhouse\"") != nullptr);
    assert(std::strstr(jsonBuf, "\"temperature\":22.80") != nullptr);
    assert(std::strstr(jsonBuf, "\"battery_mv\":3980") != nullptr);
    assert(std::strstr(jsonBuf, "\"motion\":\"ON\"") != nullptr);
    assert(std::strstr(jsonBuf, "\"pump\":\"OFF\"") != nullptr);

    // InfluxDB Line Protocol formatting
    char influxBuf[512];
    const size_t influxLen = apn::formatInfluxLine(influxBuf, sizeof(influxBuf), "espnow_sensors", pkt);
    assert(influxLen > 0);
    assert(std::strstr(influxBuf, "espnow_sensors,node=greenhouse,node_id=") != nullptr);
    assert(std::strstr(influxBuf, "temperature=22.80") != nullptr);
    assert(std::strstr(influxBuf, "battery_mv=3980i") != nullptr);
    assert(std::strstr(influxBuf, "motion=true") != nullptr);

    // Home Assistant MQTT Auto-Discovery
    char discTopic[128];
    char discJson[512];
    assert(apn::ha::buildDiscoveryTopic(discTopic, sizeof(discTopic), "homeassistant", tv.metrics[0], pkt.nodeId) > 0);
    assert(std::strstr(discTopic, "homeassistant/sensor/apn_") != nullptr);
    assert(std::strstr(discTopic, "_temperature/config") != nullptr);
    assert(apn::ha::buildSensorDiscoveryJson(discJson, sizeof(discJson), "apn", pkt.nodeId, pkt.nodeName, tv.metrics[0]) > 0);
    assert(std::strstr(discJson, "\"dev_cla\":\"temperature\"") != nullptr);
    assert(std::strstr(discJson, "{{ value_json.metrics.temperature }}") != nullptr);

    char swTopic[128];
    char swJson[512];
    assert(apn::ha::buildSwitchDiscoveryJson(swJson, sizeof(swJson), "homeassistant", "apn",
                                             pkt.nodeId, pkt.nodeName, "oled", "OLED Display",
                                             swTopic, sizeof(swTopic)) > 0);
    assert(std::strstr(swTopic, "homeassistant/switch/apn_") != nullptr);
    assert(std::strstr(swJson, "/oled/set\"") != nullptr);

    assert(!hub.isHaMetricDiscovered(pkt.nodeId, 0));
    hub.markHaMetricDiscovered(pkt.nodeId, 0);
    assert(hub.isHaMetricDiscovered(pkt.nodeId, 0));

    // Overflow + non-truncating JSON batch drain
    for (int i = 0; i < APN_UPLINK_QUEUE_SIZE + 3; ++i) {
        apn::Telemetry small;
        small.addTemperature(20.0f + static_cast<float>(i));
        assert(sensor.sendTelemetry(small));
    }
    assert(hub.uplinkCount() == APN_UPLINK_QUEUE_SIZE);
    assert(hub.getStats().uplinkDropped == 4u);

    // Small buffer fits only a subset of items cleanly without truncating JSON
    char smallBatch[320];
    size_t drained = 0;
    const size_t bLen = apn::formatJsonBatch(smallBatch, sizeof(smallBatch), hub, 10, &drained);
    assert(bLen > 2 && drained >= 1 && drained < APN_UPLINK_QUEUE_SIZE);
    assert(smallBatch[0] == '[' && smallBatch[bLen - 1] == ']');
    assert(hub.uplinkCount() == APN_UPLINK_QUEUE_SIZE - drained);
    std::printf("PASS: testUplinkQueueTelemetryJsonInfluxAndHomeAssistant\n");
}

void testUltraEasyHighLevelApi() {
    VirtualBus bus;
    const uint8_t hubMac[6] = {0x90, 0x00, 0x00, 0x00, 0x00, 0x01};
    const uint8_t oledMac[6] = {0x90, 0x00, 0x00, 0x00, 0x00, 0x02};
    const uint8_t sleepyMac[6] = {0x90, 0x00, 0x00, 0x00, 0x00, 0x03};

    VirtualRadio hubRadio(&bus, hubMac);
    VirtualRadio oledRadio(&bus, oledMac);
    VirtualRadio sleepyRadio(&bus, sleepyMac);
    apn::MemoryStorage sleepyStorage;

    AutoPairingNetwork hub, oled, sleepy;
    bus.attach(&hubRadio, &hub);
    bus.attach(&oledRadio, &oled);
    bus.attach(&sleepyRadio, &sleepy);

    int jsonCount = 0;
    int metricCount = 0;
    hub.onJson([&](const char* json) {
        assert(std::strstr(json, "\"temperature\":24.25") != nullptr);
        ++jsonCount;
    });
    hub.onMetric([&](const char* nodeName, const char* key, float val) {
        (void)nodeName;
        (void)key;
        (void)val;
        ++metricCount;
    });

    assert(hub.startHub("main-hub", 6, &hubRadio));
    assert(oled.startNode("oled", &oledRadio));
    assert(sleepy.startSleepy("bedroom", 60, &sleepyRadio, &sleepyStorage));

    // Fluent reading() builder + onJson/onMetric auto-dispatch on Hub
    assert(sleepy.reading().temperature(24.25f).humidity(51.0f).batteryPct(88).send());
    hub.update();
    assert(jsonCount == 1);
    assert(metricCount == 3);

    // 1-line turnOn/turnOff/toggle + sendDisplayText + setValue
    bool lastSw = false;
    char lastTxt[64] = {0};
    float lastVal = 0.0f;
    oled.onSwitch([&](bool on) { lastSw = on; });
    oled.onText([&](const char* t) { std::strncpy(lastTxt, t, sizeof(lastTxt) - 1); });
    oled.onValue([&](float v) { lastVal = v; });

    assert(hub.turnOn("oled") == apn::DELIVERED_NOW);
    assert(lastSw == true && oled.getSwitchState() == true);
    assert(hub.toggle("oled") == apn::DELIVERED_NOW);
    assert(lastSw == false && oled.getSwitchState() == false);
    assert(hub.sendDisplayText("oled", "Hello OLED") == apn::DELIVERED_NOW);
    assert(std::strcmp(lastTxt, "Hello OLED") == 0);
    assert(hub.setValue("oled", 19.75f) == apn::DELIVERED_NOW);
    assert(lastVal > 19.7f && lastVal < 19.8f);

    // Remote sleep interval override persisted into RTC storage
    assert(sleepy.deepSleep(60000));
    assert(hub.setSleepSeconds("bedroom", 180) == apn::QUEUED_FOR_WAKE);

    AutoPairingNetwork sleepyWake2;
    bus.engines[2] = &sleepyWake2;
    assert(sleepyWake2.startSleepy("bedroom", 60, &sleepyRadio, &sleepyStorage));
    assert(sleepyWake2.reading().temperature(24.25f).send());
    assert(sleepyWake2.getSleepOverrideMs() == 180000u);

    // Non-blocking everyMs timer
    assert(hub.everyMs(100, 0, true) == true);
    assert(hub.everyMs(100, 0, true) == false);
    g_simMillis += 100;
    assert(hub.everyMs(100, 0, true) == true);
    std::printf("PASS: testUltraEasyHighLevelApi\n");
}

}  // namespace

int main() {
    testAutoPairingAndNetworkIsolation();
    testHubCollection30NodesAndDuplicateSuppression();
    testDeepSleepWarmWakeAndChannelMigration();
    testSleepyMailboxCoalesceAndPreventSleep();
    testRemoteOledAndNodeToNodeRouting();
    testCrcRejectionAndCallbackDualTransport();
    testPriorityWifiChannelScanAndHubLiveChannelSync();
    testUplinkQueueTelemetryJsonInfluxAndHomeAssistant();
    testUltraEasyHighLevelApi();
    std::printf("ALL NETWORK TESTS PASSED\n");
    return 0;
}
