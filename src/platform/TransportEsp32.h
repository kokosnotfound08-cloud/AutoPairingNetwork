#pragma once

#if defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <string.h>

#include "../AutoPairingStorage.h"
#include "../AutoPairingTransport.h"

namespace apn {

/**
 * Lightweight ESP32 FreeRTOS background task + recursive mutex helper so
 * ESP-NOW RX/ACKs and Hub Mailbox deliveries continue smoothly every few ms
 * even while Arduino loop() blocks inside slow HTTP/TLS/Database/MQTT calls.
 */
class Esp32BackgroundPump {
public:
    typedef void (*TickFn)(void* ctx);

    Esp32BackgroundPump()
        : mutex_(nullptr),
          task_(nullptr),
          tickFn_(nullptr),
          ctx_(nullptr),
          intervalMs_(2),
          running_(false),
          exited_(true) {}

    ~Esp32BackgroundPump() {
        stop();
        if (mutex_) {
            vSemaphoreDelete(mutex_);
            mutex_ = nullptr;
        }
    }

    bool ensureMutex() {
        if (!mutex_) {
            mutex_ = xSemaphoreCreateRecursiveMutex();
        }
        return mutex_ != nullptr;
    }

    bool start(TickFn fn, void* ctx, uint32_t intervalMs = 2, int coreId = 0) {
        if (!fn || !ensureMutex()) {
            return false;
        }
        if (running_) {
            return true;
        }
        tickFn_ = fn;
        ctx_ = ctx;
        intervalMs_ = (intervalMs == 0u) ? 1u : intervalMs;
        running_ = true;
        exited_ = false;

        BaseType_t ok = pdFAIL;
        if (coreId >= 0) {
            ok = xTaskCreatePinnedToCore(
                &Esp32BackgroundPump::taskEntry, "apn_bg", 4096, this, 1, &task_, coreId);
        } else {
            ok = xTaskCreate(
                &Esp32BackgroundPump::taskEntry, "apn_bg", 4096, this, 1, &task_);
        }
        if (ok != pdPASS) {
            running_ = false;
            exited_ = true;
            task_ = nullptr;
            return false;
        }
        return true;
    }

    void stop() {
        if (!running_ && exited_) {
            return;
        }
        running_ = false;
        uint32_t waited = 0;
        while (!exited_ && waited < 250u) {
            vTaskDelay(pdMS_TO_TICKS(2));
            waited += 2u;
        }
        task_ = nullptr;
    }

    bool isRunning() const { return running_ && !exited_; }

    static void lockCallback(void* ctx) {
        Esp32BackgroundPump* self = static_cast<Esp32BackgroundPump*>(ctx);
        if (self && self->mutex_) {
            xSemaphoreTakeRecursive(self->mutex_, portMAX_DELAY);
        }
    }

    static void unlockCallback(void* ctx) {
        Esp32BackgroundPump* self = static_cast<Esp32BackgroundPump*>(ctx);
        if (self && self->mutex_) {
            xSemaphoreGiveRecursive(self->mutex_);
        }
    }

private:
    static void taskEntry(void* arg) {
        Esp32BackgroundPump* self = static_cast<Esp32BackgroundPump*>(arg);
        while (self->running_) {
            if (self->tickFn_) {
                self->tickFn_(self->ctx_);
            }
            vTaskDelay(pdMS_TO_TICKS(self->intervalMs_));
        }
        self->exited_ = true;
        self->task_ = nullptr;
        vTaskDelete(nullptr);
    }

    SemaphoreHandle_t mutex_;
    TaskHandle_t task_;
    TickFn tickFn_;
    void* ctx_;
    uint32_t intervalMs_;
    volatile bool running_;
    volatile bool exited_;
};

inline PersistedPairingState& esp32RtcStateSlot() {
    RTC_DATA_ATTR static PersistedPairingState s_rtcState;
    return s_rtcState;
}

class StorageEsp32 : public IStorage {
public:
    explicit StorageEsp32(const char* nvsNamespace = "apn") : ns_(nvsNamespace) {}

    bool loadRtc(PersistedPairingState& out) override {
        out = esp32RtcStateSlot();
        return true;
    }

    bool saveRtc(const PersistedPairingState& in) override {
        esp32RtcStateSlot() = in;
        return true;
    }

    void clearRtc() override {
        esp32RtcStateSlot().clear();
    }

    bool loadFlash(PersistedPairingState& out) override {
        Preferences prefs;
        if (!prefs.begin(ns_, true)) {
            return false;
        }
        const size_t len = prefs.getBytesLength("state");
        bool ok = false;
        if (len == sizeof(PersistedPairingState)) {
            ok = (prefs.getBytes("state", &out, sizeof(PersistedPairingState)) ==
                  sizeof(PersistedPairingState));
        }
        prefs.end();
        return ok;
    }

    bool saveFlash(const PersistedPairingState& in) override {
        Preferences prefs;
        if (!prefs.begin(ns_, false)) {
            return false;
        }
        const size_t written = prefs.putBytes("state", &in, sizeof(PersistedPairingState));
        prefs.end();
        return written == sizeof(PersistedPairingState);
    }

    void clearFlash() override {
        Preferences prefs;
        if (prefs.begin(ns_, false)) {
            prefs.remove("state");
            prefs.end();
        }
    }

private:
    const char* ns_;
};

class TransportEsp32 : public ITransport {
public:
    TransportEsp32()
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
        const wifi_mode_t currentMode = WiFi.getMode();
        if (currentMode == WIFI_OFF || currentMode == WIFI_MODE_NULL) {
            WiFi.mode(WIFI_STA);
        } else if (currentMode == WIFI_AP) {
            WiFi.mode(WIFI_AP_STA);
        }

        wifiCoexistence_ = cfg.wifiCoexistence || (cfg.role == ROLE_HUB);
        if (wifiCoexistence_ || WiFi.status() == WL_CONNECTED) {
            // Critical for ESP-NOW + WiFi STA coexistence: disable WiFi modem
            // power save so 1-ms bursts from deep-sleep sensors are not missed
            // between router DTIM beacons.
            esp_wifi_set_ps(WIFI_PS_NONE);
        }

        esp_wifi_get_mac(WIFI_IF_STA, localMac_);

        if (esp_now_init() != ESP_OK) {
            return false;
        }

        encrypt_ = cfg.useEncryption;
        memcpy(lmk_, cfg.lmk, sizeof(lmk_));
        if (encrypt_) {
            esp_now_set_pmk(cfg.pmk);
        }

        instancePtr() = this;
        esp_now_register_recv_cb(&TransportEsp32::onEspNowRecv);
        esp_now_register_send_cb(&TransportEsp32::onEspNowSend);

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
            esp_now_unregister_recv_cb();
            esp_now_unregister_send_cb();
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
        // If STA is actively connected to an AP, channel is locked to the AP's channel
        if (WiFi.status() == WL_CONNECTED) {
            channel_ = static_cast<uint8_t>(WiFi.channel());
            return channel_ == channel;
        }
        esp_wifi_set_promiscuous(true);
        const esp_err_t err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
        esp_wifi_set_promiscuous(false);
        if (err == ESP_OK) {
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
        // In ESP-IDF, channel=0 binds the peer to the current STA interface
        // channel so router channel roaming never triggers ESP_ERR_ESPNOW_CHAN.
        const uint8_t peerCh = (wifiCoexistence_ && WiFi.status() == WL_CONNECTED) ? 0u : channel;

        if (isBcast) {
            esp_now_peer_info_t peerInfo;
            memset(&peerInfo, 0, sizeof(peerInfo));
            memcpy(peerInfo.peer_addr, mac, 6);
            peerInfo.channel = peerCh;
            peerInfo.encrypt = false;
            peerInfo.ifidx = WIFI_IF_STA;
            if (esp_now_is_peer_exist(mac)) {
                return esp_now_mod_peer(&peerInfo) == ESP_OK;
            }
            return esp_now_add_peer(&peerInfo) == ESP_OK;
        }

        // Check LRU unicast table
        for (size_t i = 0; i < MAX_HW_PEERS; ++i) {
            if (hwPeers_[i].inUse && memcmp(hwPeers_[i].mac, mac, 6) == 0) {
                hwPeers_[i].lastUsed = ++peerSeq_;
                if (hwPeers_[i].channel != peerCh || hwPeers_[i].encrypt != useEnc) {
                    esp_now_peer_info_t peerInfo;
                    memset(&peerInfo, 0, sizeof(peerInfo));
                    memcpy(peerInfo.peer_addr, mac, 6);
                    peerInfo.channel = peerCh;
                    peerInfo.encrypt = useEnc;
                    peerInfo.ifidx = WIFI_IF_STA;
                    if (useEnc) {
                        memcpy(peerInfo.lmk, lmk_, sizeof(lmk_));
                    }
                    esp_now_mod_peer(&peerInfo);
                    hwPeers_[i].channel = peerCh;
                    hwPeers_[i].encrypt = useEnc;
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

        esp_now_peer_info_t peerInfo;
        memset(&peerInfo, 0, sizeof(peerInfo));
        memcpy(peerInfo.peer_addr, mac, 6);
        peerInfo.channel = peerCh;
        peerInfo.encrypt = useEnc;
        peerInfo.ifidx = WIFI_IF_STA;
        if (useEnc) {
            memcpy(peerInfo.lmk, lmk_, sizeof(lmk_));
        }

        if (esp_now_is_peer_exist(mac)) {
            esp_now_del_peer(mac);
        }
        if (esp_now_add_peer(&peerInfo) != ESP_OK) {
            return false;
        }

        hwPeers_[slot].inUse = true;
        memcpy(hwPeers_[slot].mac, mac, 6);
        hwPeers_[slot].channel = peerCh;
        hwPeers_[slot].encrypt = useEnc;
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
        const esp_err_t err = esp_now_send(dstMac, data, len);
        if (err != ESP_OK) {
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
        while (rxTail_ != rxHead_) {
            const RxSlot& slot = rxQueue_[rxTail_];
            deliverRx(slot.srcMac, slot.data, slot.len, slot.rssi);
            rxTail_ = static_cast<uint8_t>((rxTail_ + 1u) % APN_RX_QUEUE_SIZE);
        }
    }

private:
    static const size_t MAX_HW_PEERS = 16;

    struct HwPeer {
        bool inUse;
        uint8_t mac[6];
        uint8_t channel;
        bool encrypt;
        uint32_t lastUsed;
    };

    struct RxSlot {
        uint8_t srcMac[6];
        uint8_t data[APN_MAX_FRAME_SIZE];
        uint16_t len;
        int8_t rssi;
    };

    static bool isBroadcastMac(const uint8_t mac[6]) {
        for (int i = 0; i < 6; ++i) {
            if (mac[i] != 0xFFu) return false;
        }
        return true;
    }

    void enqueueFromCb(const uint8_t* mac, const uint8_t* data, int len, int8_t rssi) {
        if (!mac || !data || len <= 0 || len > static_cast<int>(APN_MAX_FRAME_SIZE)) {
            return;
        }
        const uint8_t nextHead = static_cast<uint8_t>((rxHead_ + 1u) % APN_RX_QUEUE_SIZE);
        if (nextHead == rxTail_) {
            return;  // Queue full; drop newest
        }
        RxSlot& slot = rxQueue_[rxHead_];
        memcpy(slot.srcMac, mac, 6);
        memcpy(slot.data, data, static_cast<size_t>(len));
        slot.len = static_cast<uint16_t>(len);
        slot.rssi = rssi;
        rxHead_ = nextHead;
    }

    static TransportEsp32*& instancePtr() {
        static TransportEsp32* ptr = nullptr;
        return ptr;
    }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
        TransportEsp32* self = instancePtr();
        if (!self || !info) return;
        const int8_t rssi = info->rx_ctrl ? static_cast<int8_t>(info->rx_ctrl->rssi) : 0;
        self->enqueueFromCb(info->src_addr, data, len, rssi);
    }
#else
    static void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
        TransportEsp32* self = instancePtr();
        if (!self) return;
        self->enqueueFromCb(mac, data, len, 0);
    }
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
    static void onEspNowSend(const wifi_tx_info_t* txInfo, esp_now_send_status_t status) {
        (void)txInfo;
        TransportEsp32* self = instancePtr();
        if (!self) return;
        self->txOk_ = (status == ESP_NOW_SEND_SUCCESS);
        self->txDone_ = true;
    }
#else
    static void onEspNowSend(const uint8_t* mac, esp_now_send_status_t status) {
        (void)mac;
        TransportEsp32* self = instancePtr();
        if (!self) return;
        self->txOk_ = (status == ESP_NOW_SEND_SUCCESS);
        self->txDone_ = true;
    }
#endif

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

#endif  // ARDUINO_ARCH_ESP32 && !APN_FORCE_UDP_TRANSPORT
