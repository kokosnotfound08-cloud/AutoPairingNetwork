#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AutoPairingConfig.h"

namespace apn {

typedef void (*TransportRxCallback)(void* ctx,
                                    const uint8_t srcMac[6],
                                    const uint8_t* data,
                                    size_t len,
                                    int8_t rssi);

/**
 * Abstract link-layer transport interface.
 * Implement this to run AutoPairingNetwork over ESP-NOW, WiFi UDP, LoRa,
 * nRF24L01, UART, RS-485, or simulated test buses.
 */
class ITransport {
public:
    virtual ~ITransport() {}

    virtual bool begin(const Config& cfg) = 0;
    virtual void end() = 0;

    virtual bool setChannel(uint8_t channel) = 0;
    virtual uint8_t getChannel() const = 0;

    virtual void getLocalMac(uint8_t outMac[6]) const = 0;
    virtual bool addPeer(const uint8_t mac[6], uint8_t channel, bool encrypt) = 0;

    /**
     * Sends a frame to `dstMac` (or broadcast FF:FF:FF:FF:FF:FF).
     * When `waitTxAck` is true on supported radios, returns link-level TX status.
     */
    virtual bool send(const uint8_t dstMac[6],
                      const uint8_t* data,
                      size_t len,
                      bool waitTxAck = false) = 0;

    /**
     * Pumps incoming frames from hardware/ISR buffers and delivers them via
     * the registered RxCallback.
     */
    virtual void poll() = 0;

    virtual bool supportsChannelScan() const {
        return true;
    }

    virtual void setRxCallback(TransportRxCallback cb, void* ctx) {
        rxCb_ = cb;
        rxCtx_ = ctx;
    }

protected:
    ITransport() : rxCb_(nullptr), rxCtx_(nullptr) {}

    void deliverRx(const uint8_t srcMac[6],
                   const uint8_t* data,
                   size_t len,
                   int8_t rssi) {
        if (rxCb_) {
            rxCb_(rxCtx_, srcMac, data, len, rssi);
        }
    }

    TransportRxCallback rxCb_;
    void* rxCtx_;
};

/**
 * Lightweight adapter allowing users to plug in custom radios (LoRa, nRF24,
 * Serial, CAN) with simple C callbacks without subclassing ITransport.
 */
class CallbackTransport : public ITransport {
public:
    typedef bool (*BeginFn)(void* user, const Config& cfg);
    typedef void (*EndFn)(void* user);
    typedef bool (*SetChannelFn)(void* user, uint8_t ch);
    typedef void (*GetMacFn)(void* user, uint8_t outMac[6]);
    typedef bool (*SendFn)(void* user, const uint8_t dstMac[6], const uint8_t* data, size_t len);
    typedef void (*PollFn)(void* user, CallbackTransport* self);

    CallbackTransport()
        : user_(nullptr),
          beginFn_(nullptr),
          endFn_(nullptr),
          setChannelFn_(nullptr),
          getMacFn_(nullptr),
          sendFn_(nullptr),
          pollFn_(nullptr),
          channel_(1),
          supportsScan_(true) {
        memset(localMac_, 0, sizeof(localMac_));
    }

    void setContext(void* user) { user_ = user; }
    void setBeginCallback(BeginFn fn) { beginFn_ = fn; }
    void setEndCallback(EndFn fn) { endFn_ = fn; }
    void setChannelCallback(SetChannelFn fn) { setChannelFn_ = fn; }
    void setMacCallback(GetMacFn fn) { getMacFn_ = fn; }
    void setSendCallback(SendFn fn) { sendFn_ = fn; }
    void setPollCallback(PollFn fn) { pollFn_ = fn; }
    void setSupportsChannelScan(bool enabled) { supportsScan_ = enabled; }
    void setLocalMac(const uint8_t mac[6]) { memcpy(localMac_, mac, 6); }

    void pushIncoming(const uint8_t srcMac[6], const uint8_t* data, size_t len, int8_t rssi = 0) {
        deliverRx(srcMac, data, len, rssi);
    }

    bool begin(const Config& cfg) override {
        channel_ = cfg.channel;
        if (beginFn_) {
            return beginFn_(user_, cfg);
        }
        return true;
    }

    void end() override {
        if (endFn_) {
            endFn_(user_);
        }
    }

    bool setChannel(uint8_t channel) override {
        channel_ = channel;
        if (setChannelFn_) {
            return setChannelFn_(user_, channel);
        }
        return true;
    }

    uint8_t getChannel() const override {
        return channel_;
    }

    void getLocalMac(uint8_t outMac[6]) const override {
        if (getMacFn_) {
            getMacFn_(user_, outMac);
        } else {
            memcpy(outMac, localMac_, 6);
        }
    }

    bool addPeer(const uint8_t mac[6], uint8_t channel, bool encrypt) override {
        (void)mac;
        (void)channel;
        (void)encrypt;
        return true;
    }

    bool send(const uint8_t dstMac[6],
              const uint8_t* data,
              size_t len,
              bool waitTxAck = false) override {
        (void)waitTxAck;
        if (!sendFn_) {
            return false;
        }
        return sendFn_(user_, dstMac, data, len);
    }

    void poll() override {
        if (pollFn_) {
            pollFn_(user_, this);
        }
    }

    bool supportsChannelScan() const override {
        return supportsScan_;
    }

private:
    void* user_;
    BeginFn beginFn_;
    EndFn endFn_;
    SetChannelFn setChannelFn_;
    GetMacFn getMacFn_;
    SendFn sendFn_;
    PollFn pollFn_;
    uint8_t localMac_[6];
    uint8_t channel_;
    bool supportsScan_;
};

/**
 * Bridges two ITransport instances behind a single Engine (for example, an ESP32
 * Hub talking native ESP-NOW to battery sensors AND WiFi UDP to an Arduino UNO R4 WiFi).
 */
class DualTransport : public ITransport {
public:
    DualTransport(ITransport* primary, ITransport* secondary)
        : primary_(primary), secondary_(secondary), secondaryCount_(0) {
        memset(secondaryPeers_, 0, sizeof(secondaryPeers_));
    }

    bool begin(const Config& cfg) override {
        bool ok1 = false;
        bool ok2 = false;
        if (primary_) {
            primary_->setRxCallback(&DualTransport::onPrimaryRx, this);
            ok1 = primary_->begin(cfg);
        }
        if (secondary_) {
            secondary_->setRxCallback(&DualTransport::onSecondaryRx, this);
            ok2 = secondary_->begin(cfg);
        }
        return ok1 || ok2;
    }

    void end() override {
        if (primary_) primary_->end();
        if (secondary_) secondary_->end();
    }

    bool setChannel(uint8_t channel) override {
        bool ok = false;
        if (primary_) ok = primary_->setChannel(channel) || ok;
        if (secondary_) ok = secondary_->setChannel(channel) || ok;
        return ok;
    }

    uint8_t getChannel() const override {
        if (primary_) return primary_->getChannel();
        if (secondary_) return secondary_->getChannel();
        return 1;
    }

    void getLocalMac(uint8_t outMac[6]) const override {
        if (primary_) {
            primary_->getLocalMac(outMac);
        } else if (secondary_) {
            secondary_->getLocalMac(outMac);
        } else {
            memset(outMac, 0, 6);
        }
    }

    bool addPeer(const uint8_t mac[6], uint8_t channel, bool encrypt) override {
        if (isBroadcastMac(mac)) {
            bool ok = false;
            if (primary_) ok = primary_->addPeer(mac, channel, encrypt) || ok;
            if (secondary_) ok = secondary_->addPeer(mac, channel, encrypt) || ok;
            return ok;
        }
        if (isSecondaryPeer(mac) && secondary_) {
            return secondary_->addPeer(mac, channel, encrypt);
        }
        if (primary_) {
            return primary_->addPeer(mac, channel, encrypt);
        }
        if (secondary_) {
            return secondary_->addPeer(mac, channel, encrypt);
        }
        return false;
    }

    bool send(const uint8_t dstMac[6],
              const uint8_t* data,
              size_t len,
              bool waitTxAck = false) override {
        if (isBroadcastMac(dstMac)) {
            bool ok = false;
            if (primary_) ok = primary_->send(dstMac, data, len, waitTxAck) || ok;
            if (secondary_) ok = secondary_->send(dstMac, data, len, waitTxAck) || ok;
            return ok;
        }
        if (isSecondaryPeer(dstMac)) {
            return secondary_ ? secondary_->send(dstMac, data, len, waitTxAck) : false;
        }
        if (primary_) {
            return primary_->send(dstMac, data, len, waitTxAck);
        }
        return secondary_ ? secondary_->send(dstMac, data, len, waitTxAck) : false;
    }

    void poll() override {
        if (primary_) primary_->poll();
        if (secondary_) secondary_->poll();
    }

    bool supportsChannelScan() const override {
        if (primary_) return primary_->supportsChannelScan();
        if (secondary_) return secondary_->supportsChannelScan();
        return false;
    }

private:
    static bool isBroadcastMac(const uint8_t mac[6]) {
        for (int i = 0; i < 6; ++i) {
            if (mac[i] != 0xFFu) return false;
        }
        return true;
    }

    static void onPrimaryRx(void* ctx,
                            const uint8_t srcMac[6],
                            const uint8_t* data,
                            size_t len,
                            int8_t rssi) {
        DualTransport* self = static_cast<DualTransport*>(ctx);
        self->removeSecondaryPeer(srcMac);
        self->deliverRx(srcMac, data, len, rssi);
    }

    static void onSecondaryRx(void* ctx,
                              const uint8_t srcMac[6],
                              const uint8_t* data,
                              size_t len,
                              int8_t rssi) {
        DualTransport* self = static_cast<DualTransport*>(ctx);
        self->rememberSecondaryPeer(srcMac);
        self->deliverRx(srcMac, data, len, rssi);
    }

    bool isSecondaryPeer(const uint8_t mac[6]) const {
        for (size_t i = 0; i < secondaryCount_; ++i) {
            if (memcmp(secondaryPeers_[i], mac, 6) == 0) {
                return true;
            }
        }
        return false;
    }

    void rememberSecondaryPeer(const uint8_t mac[6]) {
        if (isSecondaryPeer(mac)) {
            return;
        }
        if (secondaryCount_ < APN_MAX_NODES) {
            memcpy(secondaryPeers_[secondaryCount_++], mac, 6);
        } else {
            // Shift oldest out
            for (size_t i = 1; i < APN_MAX_NODES; ++i) {
                memcpy(secondaryPeers_[i - 1], secondaryPeers_[i], 6);
            }
            memcpy(secondaryPeers_[APN_MAX_NODES - 1], mac, 6);
        }
    }

    void removeSecondaryPeer(const uint8_t mac[6]) {
        for (size_t i = 0; i < secondaryCount_; ++i) {
            if (memcmp(secondaryPeers_[i], mac, 6) == 0) {
                for (size_t j = i + 1; j < secondaryCount_; ++j) {
                    memcpy(secondaryPeers_[j - 1], secondaryPeers_[j], 6);
                }
                --secondaryCount_;
                return;
            }
        }
    }

    ITransport* primary_;
    ITransport* secondary_;
    uint8_t secondaryPeers_[APN_MAX_NODES][6];
    size_t secondaryCount_;
};

}  // namespace apn
