#pragma once

#if defined(ARDUINO_ARCH_ESP8266) && !defined(APN_FORCE_UDP_TRANSPORT)

#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <espnow.h>
#include <string.h>

extern "C" {
#include <user_interface.h>
}

#include "../AutoPairingStorage.h"
#include "../AutoPairingTransport.h"

namespace apn {

class StorageEsp8266 : public IStorage {
public:
    StorageEsp8266(uint32_t rtcOffset = 64u, int eepromOffset = 0)
        : rtcOffset_(rtcOffset), eepromOffset_(eepromOffset) {}

    bool loadRtc(PersistedPairingState& out) override {
        return ESP.rtcUserMemoryRead(
            rtcOffset_, reinterpret_cast<uint32_t*>(&out), sizeof(PersistedPairingState));
    }

    bool saveRtc(const PersistedPairingState& in) override {
        PersistedPairingState copy = in;
        return ESP.rtcUserMemoryWrite(
            rtcOffset_, reinterpret_cast<uint32_t*>(&copy), sizeof(PersistedPairingState));
    }

    void clearRtc() override {
        PersistedPairingState empty;
        empty.magic = 0;
        ESP.rtcUserMemoryWrite(
            rtcOffset_, reinterpret_cast<uint32_t*>(&empty), sizeof(PersistedPairingState));
    }

    bool loadFlash(PersistedPairingState& out) override {
        EEPROM.begin(eepromOffset_ + static_cast<int>(sizeof(PersistedPairingState)));
        EEPROM.get(eepromOffset_, out);
        EEPROM.end();
        return true;
    }

    bool saveFlash(const PersistedPairingState& in) override {
        EEPROM.begin(eepromOffset_ + static_cast<int>(sizeof(PersistedPairingState)));
        EEPROM.put(eepromOffset_, in);
        const bool ok = EEPROM.commit();
        EEPROM.end();
        return ok;
    }

    void clearFlash() override {
        PersistedPairingState empty;
        empty.magic = 0;
        EEPROM.begin(eepromOffset_ + static_cast<int>(sizeof(PersistedPairingState)));
        EEPROM.put(eepromOffset_, empty);
        EEPROM.commit();
        EEPROM.end();
    }

private:
    uint32_t rtcOffset_;
    int eepromOffset_;
};

class TransportEsp8266 : public ITransport {
public:
    TransportEsp8266()
        : initialized_(false),
          channel_(1),
          encrypt_(false),
          wifiCoexistence_(true),
          peerSeq_(0),
          rxHead_(0),
          rxTail_(0),
          txDone_(false),
          txOk_(false) {
        memset(localMac_, 0, sizeof(localMac_));
        memset(lmk_, 0, sizeof(lmk_));
        memset(hwPeers_, 0, sizeof(hwPeers_));
    }

    bool begin(const Config& cfg) override {
        end();

        WiFi.persistent(false);
        const WiFiMode_t currentMode = WiFi.getMode();
        if (currentMode == WIFI_OFF) {
            WiFi.mode(WIFI_STA);
        } else if (currentMode == WIFI_AP) {
            WiFi.mode(WIFI_AP_STA);
        }

        wifiCoexistence_ = cfg.wifiCoexistence || (cfg.role == ROLE_HUB);
        if (wifiCoexistence_ || WiFi.status() == WL_CONNECTED) {
            // Keep radio receiver awake so sleepy ESP-NOW bursts aren't missed
            wifi_set_sleep_type(NONE_SLEEP_T);
        } else {
            WiFi.disconnect();
        }

        wifi_get_macaddr(STATION_IF, localMac_);

        if (esp_now_init() != 0) {
            return false;
        }
        esp_now_set_self_role(ESP_NOW_ROLE_COMBO);

        encrypt_ = cfg.useEncryption;
        memcpy(lmk_, cfg.lmk, sizeof(lmk_));
        if (encrypt_) {
            esp_now_set_kok(const_cast<uint8_t*>(cfg.pmk), 16);
        }

        instancePtr() = this;
        esp_now_register_recv_cb(&TransportEsp8266::onEspNowRecv);
        esp_now_register_send_cb(&TransportEsp8266::onEspNowSend);

        if (WiFi.status() == WL_CONNECTED) {
            const uint8_t wifiCh = static_cast<uint8_t>(WiFi.channel());
            channel_ = (wifiCh >= 1u && wifiCh <= 14u) ? wifiCh : 1u;
        } else {
            channel_ = (cfg.channel >= 1u && cfg.channel <= 14u) ? cfg.channel : 1u;
            setChannel(channel_);
        }
        initialized_ = true;
        return true;
    }

    void end() override {
        if (initialized_) {
            esp_now_deinit();
            initialized_ = false;
        }
        if (instancePtr() == this) {
            instancePtr() = nullptr;
        }
        rxHead_ = 0;
        rxTail_ = 0;
        memset(hwPeers_, 0, sizeof(hwPeers_));
    }

    bool setChannel(uint8_t channel) override {
        if (channel < 1u || channel > 14u) {
            return false;
        }
        if (WiFi.status() == WL_CONNECTED) {
            channel_ = static_cast<uint8_t>(WiFi.channel());
            return channel_ == channel;
        }
        if (wifi_set_channel(channel)) {
            channel_ = channel;
            return true;
        }
        return false;
    }

    uint8_t getChannel() const override {
        if (WiFi.status() == WL_CONNECTED) {
            const uint8_t wifiCh = static_cast<uint8_t>(WiFi.channel());
            if (wifiCh >= 1u && wifiCh <= 14u) {
                return wifiCh;
            }
        }
        return channel_;
    }

    void getLocalMac(uint8_t outMac[6]) const override {
        memcpy(outMac, localMac_, 6);
    }

    bool addPeer(const uint8_t mac[6], uint8_t channel, bool encrypt) override {
        if (!initialized_) {
            return false;
        }
        const bool isBcast = isBroadcastMac(mac);
        const bool useEnc = isBcast ? false : encrypt;
        uint8_t* macMut = const_cast<uint8_t*>(mac);

        if (isBcast) {
            if (esp_now_is_peer_exist(macMut) > 0) {
                return esp_now_set_peer_channel(macMut, channel) == 0;
            }
            return esp_now_add_peer(macMut, ESP_NOW_ROLE_COMBO, channel, nullptr, 0) == 0;
        }

        for (size_t i = 0; i < MAX_HW_PEERS; ++i) {
            if (hwPeers_[i].inUse && memcmp(hwPeers_[i].mac, mac, 6) == 0) {
                hwPeers_[i].lastUsed = ++peerSeq_;
                if (hwPeers_[i].channel != channel) {
                    esp_now_set_peer_channel(macMut, channel);
                    hwPeers_[i].channel = channel;
                }
                return true;
            }
        }

        size_t slot = MAX_HW_PEERS;
        uint32_t oldestSeq = 0xFFFFFFFFu;
        size_t oldestIdx = 0;
        for (size_t i = 0; i < MAX_HW_PEERS; ++i) {
            if (!hwPeers_[i].inUse) {
                slot = i;
                break;
            }
            if (hwPeers_[i].lastUsed < oldestSeq) {
                oldestSeq = hwPeers_[i].lastUsed;
                oldestIdx = i;
            }
        }

        if (slot == MAX_HW_PEERS) {
            slot = oldestIdx;
            esp_now_del_peer(hwPeers_[slot].mac);
            hwPeers_[slot].inUse = false;
        }

        if (esp_now_is_peer_exist(macMut) > 0) {
            esp_now_del_peer(macMut);
        }

        const int res = esp_now_add_peer(
            macMut,
            ESP_NOW_ROLE_COMBO,
            channel,
            useEnc ? lmk_ : nullptr,
            useEnc ? 16 : 0);
        if (res != 0) {
            return false;
        }

        hwPeers_[slot].inUse = true;
        memcpy(hwPeers_[slot].mac, mac, 6);
        hwPeers_[slot].channel = channel;
        hwPeers_[slot].lastUsed = ++peerSeq_;
        return true;
    }

    bool send(const uint8_t dstMac[6],
              const uint8_t* data,
              size_t len,
              bool waitTxAck = false) override {
        if (!initialized_ || !data || len == 0 || len > APN_MAX_FRAME_SIZE) {
            return false;
        }
        addPeer(dstMac, channel_, encrypt_);

        txDone_ = false;
        txOk_ = false;
        const int res = esp_now_send(
            const_cast<uint8_t*>(dstMac), const_cast<uint8_t*>(data), static_cast<int>(len));
        if (res != 0) {
            return false;
        }
        if (!waitTxAck) {
            return true;
        }

        const uint32_t start = ::millis();
        while (!txDone_ && (::millis() - start) < 25u) {
            ::yield();
        }
        return txDone_ && txOk_;
    }

    void poll() override {
        if (initialized_ && WiFi.status() == WL_CONNECTED) {
            const uint8_t liveCh = static_cast<uint8_t>(WiFi.channel());
            if (liveCh >= 1u && liveCh <= 14u && liveCh != channel_) {
                channel_ = liveCh;
                for (size_t i = 0; i < MAX_HW_PEERS; ++i) {
                    if (hwPeers_[i].inUse) {
                        esp_now_set_peer_channel(hwPeers_[i].mac, channel_);
                        hwPeers_[i].channel = channel_;
                    }
                }
            }
        }
        while (rxTail_ != rxHead_) {
            const RxSlot& slot = rxQueue_[rxTail_];
            deliverRx(slot.srcMac, slot.data, slot.len, 0);
            rxTail_ = static_cast<uint8_t>((rxTail_ + 1u) % APN_RX_QUEUE_SIZE);
        }
    }

private:
    static const size_t MAX_HW_PEERS = 16;

    struct HwPeer {
        bool inUse;
        uint8_t mac[6];
        uint8_t channel;
        uint32_t lastUsed;
    };

    struct RxSlot {
        uint8_t srcMac[6];
        uint8_t data[APN_MAX_FRAME_SIZE];
        uint16_t len;
    };

    static TransportEsp8266*& instancePtr() {
        static TransportEsp8266* ptr = nullptr;
        return ptr;
    }

    static bool isBroadcastMac(const uint8_t mac[6]) {
        for (int i = 0; i < 6; ++i) {
            if (mac[i] != 0xFFu) return false;
        }
        return true;
    }

    static void onEspNowRecv(uint8_t* mac, uint8_t* data, uint8_t len) {
        TransportEsp8266* self = instancePtr();
        if (!self || !mac || !data || len == 0 || len > APN_MAX_FRAME_SIZE) {
            return;
        }
        const uint8_t nextHead = static_cast<uint8_t>((self->rxHead_ + 1u) % APN_RX_QUEUE_SIZE);
        if (nextHead == self->rxTail_) {
            return;
        }
        RxSlot& slot = self->rxQueue_[self->rxHead_];
        memcpy(slot.srcMac, mac, 6);
        memcpy(slot.data, data, len);
        slot.len = len;
        self->rxHead_ = nextHead;
    }

    static void onEspNowSend(uint8_t* mac, uint8_t status) {
        (void)mac;
        TransportEsp8266* self = instancePtr();
        if (!self) return;
        self->txOk_ = (status == 0);
        self->txDone_ = true;
    }

    bool initialized_;
    uint8_t localMac_[6];
    uint8_t channel_;
    bool encrypt_;
    bool wifiCoexistence_;
    uint8_t lmk_[16];
    uint32_t peerSeq_;
    HwPeer hwPeers_[MAX_HW_PEERS];

    RxSlot rxQueue_[APN_RX_QUEUE_SIZE];
    volatile uint8_t rxHead_;
    volatile uint8_t rxTail_;

    volatile bool txDone_;
    volatile bool txOk_;
};

}  // namespace apn

#endif  // ARDUINO_ARCH_ESP8266 && !APN_FORCE_UDP_TRANSPORT
