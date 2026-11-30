#pragma once

#include "AutoPairingConfig.h"
#include "AutoPairingEasyHttp.h"
#include "AutoPairingEngine.h"
#include "AutoPairingProtocol.h"
#include "AutoPairingStorage.h"
#include "AutoPairingTelemetry.h"
#include "AutoPairingTransport.h"
#include "AutoPairingTypes.h"
#include "platform/PlatformHal.h"

#if !defined(APN_NO_PLATFORM_TRANSPORT)
#include "platform/TransportEsp32.h"
#include "platform/TransportEsp8266.h"
#include "platform/TransportArduinoUdp.h"
#endif

namespace apn {

namespace hal {

inline ITransport* defaultTransport() {
#if !defined(APN_NO_PLATFORM_TRANSPORT)
#if defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)
    static TransportEsp32 s_transport;
    return &s_transport;
#elif defined(ARDUINO_ARCH_ESP8266) && !defined(APN_FORCE_UDP_TRANSPORT)
    static TransportEsp8266 s_transport;
    return &s_transport;
#elif defined(APN_HAS_ARDUINO_UDP_TRANSPORT)
    static TransportArduinoUdp s_transport;
    return &s_transport;
#else
    return nullptr;
#endif
#else
    return nullptr;
#endif
}

inline IStorage* defaultStorage() {
#if !defined(APN_NO_PLATFORM_TRANSPORT)
#if defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)
    static StorageEsp32 s_storage;
    return &s_storage;
#elif defined(ARDUINO_ARCH_ESP8266) && !defined(APN_FORCE_UDP_TRANSPORT)
    static StorageEsp8266 s_storage;
    return &s_storage;
#elif defined(APN_HAS_ARDUINO_UDP_TRANSPORT)
    static StorageArduinoUdp s_storage;
    return &s_storage;
#else
    static MemoryStorage s_storage;
    return &s_storage;
#endif
#else
    static MemoryStorage s_storage;
    return &s_storage;
#endif
}

}  // namespace hal

typedef Callback<void(bool on)> SwitchCallback;
typedef Callback<void(const char* text)> TextCallback;
typedef Callback<void(float value)> ValueCallback;
typedef Callback<void(const char* json)> JsonCallback;
typedef Callback<void(const char* nodeName, const char* key, float value)> MetricCallback;

class Network;

/**
 * Fluent zero-boilerplate telemetry builder returned by `net.reading()`.
 *
 * Example:
 *   net.reading().temperature(22.8).humidity(48.5).batteryPct(90).sendAndSleep(60);
 */
class ReadingBuilder {
public:
    explicit ReadingBuilder(Network& net) : net_(net) {}

    ReadingBuilder& temperature(float celsius) { t_.addTemperature(celsius); return *this; }
    ReadingBuilder& humidity(float pct) { t_.addHumidity(pct); return *this; }
    ReadingBuilder& pressureHpa(float hpa) { t_.addPressureHpa(hpa); return *this; }
    ReadingBuilder& batteryMv(uint16_t mv) { t_.addBatteryMv(mv); return *this; }
    ReadingBuilder& batteryPct(uint8_t pct) { t_.addBatteryPct(pct); return *this; }
    ReadingBuilder& lux(float lx) { t_.addLux(lx); return *this; }
    ReadingBuilder& co2Ppm(uint16_t ppm) { t_.addCo2Ppm(ppm); return *this; }
    ReadingBuilder& voltage(float v) { t_.addVoltage(v); return *this; }
    ReadingBuilder& currentMa(float ma) { t_.addCurrentMa(ma); return *this; }
    ReadingBuilder& powerW(float w) { t_.addPowerW(w); return *this; }
    ReadingBuilder& distanceCm(float cm) { t_.addDistanceCm(cm); return *this; }
    ReadingBuilder& moisturePct(float pct) { t_.addMoisturePct(pct); return *this; }
    ReadingBuilder& door(bool open) { t_.addDoor(open); return *this; }
    ReadingBuilder& motion(bool detected) { t_.addMotion(detected); return *this; }
    ReadingBuilder& switchState(bool on) { t_.addSwitchState(on); return *this; }
    ReadingBuilder& custom(const char* key, float val) { t_.addCustomFloat(key, val); return *this; }
    ReadingBuilder& customInt(const char* key, int32_t val) { t_.addCustomInt(key, val); return *this; }
    ReadingBuilder& customBool(const char* key, bool val) { t_.addCustomBool(key, val); return *this; }

    bool send(bool requireAck = true);
    bool sendAndSleep(uint32_t defaultSeconds);
    bool sendAndSleepMs(uint32_t defaultMs);

private:
    Network& net_;
    Telemetry t_;
};

/**
 * High-level user entry point for AutoPairingNetwork.
 * Automatically selects the native platform transport (ESP-NOW on ESP32/ESP8266,
 * WiFi UDP on Arduino WiFi boards) unless a custom ITransport* is supplied.
 */
class Network : public Engine {
public:
    using Engine::begin;

    Network()
        : activeTransport_(nullptr),
          easyNetworkName_("apn-default"),
          wifiManaged_(false),
          wifiConnecting_(false),
          wifiSsid_(nullptr),
          wifiPass_(nullptr),
          wifiRetryIntervalMs_(20000),
          wifiRetryWindowMs_(4000),
          wifiLastAttemptMs_(0),
          switchState_(false),
          boundPin_(-1),
          boundPinActiveLow_(false),
          allowRemotePin_(false),
          keepAwakeOnSwitch_(false),
          boundButtonPin_(-1),
          boundButtonActiveLow_(true),
          boundButtonLastRaw_(true),
          boundButtonLastChangeMs_(0) {
        memset(boundButtonTarget_, 0, sizeof(boundButtonTarget_));
        memset(timers_, 0, sizeof(timers_));
        Engine::onCommand([this](const PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
            this->dispatchCommand(info, cmdId, payload, len);
        });
    }

    ~Network() {
        stopBackgroundTask();
    }

    // =========================================================================
    // Ultra-Easy Zero-Boilerplate Starters (optional setNetwork("my-home"))
    // =========================================================================

    void setNetwork(const char* networkName) {
        if (networkName && networkName[0]) {
            easyNetworkName_ = networkName;
        }
    }

    bool startHub(const char* hubName = "hub",
                  uint8_t channel = 1,
                  ITransport* transport = nullptr,
                  IStorage* storage = nullptr) {
        return beginHub(easyNetworkName_, channel, hubName, transport, storage);
    }

    /**
     * Connects to WiFi AND starts a Gateway Hub in a single call.
     */
    bool startGateway(const char* wifiSsid,
                      const char* wifiPass,
                      const char* hubName = "gateway",
                      uint8_t fallbackChannel = 1,
                      bool startAsyncTaskOnEsp32 = true,
                      ITransport* transport = nullptr,
                      IStorage* storage = nullptr) {
        connectWiFi(wifiSsid, wifiPass);
        return beginGatewayHub(
            easyNetworkName_, hubName, fallbackChannel, startAsyncTaskOnEsp32, transport, storage);
    }

    bool startNode(const char* nodeName,
                   ITransport* transport = nullptr,
                   IStorage* storage = nullptr) {
        return beginNode(easyNetworkName_, nodeName, transport, storage);
    }

    bool startSleepy(const char* nodeName,
                     uint32_t defaultSleepSeconds = 60,
                     ITransport* transport = nullptr,
                     IStorage* storage = nullptr) {
        return beginSleepyNode(
            easyNetworkName_, nodeName, defaultSleepSeconds * 1000UL, transport, storage);
    }

    /**
     * Enters deep sleep for `defaultSeconds` (or uses the remotely configured
     * interval if the Hub sent `setSleepSeconds()`).
     */
    bool sleepSeconds(uint32_t defaultSeconds) {
        const uint32_t ov = getSleepOverrideMs();
        const uint32_t ms = (ov > 0u) ? ov : (defaultSeconds * 1000UL);
        return deepSleep(ms);
    }

    /**
     * Starts a fluent telemetry builder chain:
     *   net.reading().temperature(22.5).humidity(50.0).send();
     *   net.reading().temperature(22.5).batteryPct(90).sendAndSleep(60);
     */
    ReadingBuilder reading() {
        return ReadingBuilder(*this);
    }

    // =========================================================================
    // 1-Line Remote Control Actions (Works for Hub -> Node & Node -> Node)
    // =========================================================================

    DeliveryStatus setSwitch(const char* targetName, bool on, bool queueIfAsleep = true) {
        const uint8_t action = on ? 1u : 0u;
        return sendCommand(targetName, proto::SYS_CMD_SWITCH, action, queueIfAsleep);
    }

    DeliveryStatus setSwitch(uint16_t targetNodeId, bool on, bool queueIfAsleep = true) {
        const uint8_t action = on ? 1u : 0u;
        return sendCommand(targetNodeId, proto::SYS_CMD_SWITCH, action, queueIfAsleep);
    }

    DeliveryStatus turnOn(const char* targetName, bool queueIfAsleep = true) {
        return setSwitch(targetName, true, queueIfAsleep);
    }

    DeliveryStatus turnOn(uint16_t targetNodeId, bool queueIfAsleep = true) {
        return setSwitch(targetNodeId, true, queueIfAsleep);
    }

    DeliveryStatus turnOff(const char* targetName, bool queueIfAsleep = true) {
        return setSwitch(targetName, false, queueIfAsleep);
    }

    DeliveryStatus turnOff(uint16_t targetNodeId, bool queueIfAsleep = true) {
        return setSwitch(targetNodeId, false, queueIfAsleep);
    }

    DeliveryStatus toggle(const char* targetName, bool queueIfAsleep = true) {
        const uint8_t action = 2u;
        return sendCommand(targetName, proto::SYS_CMD_SWITCH, action, queueIfAsleep);
    }

    DeliveryStatus toggle(uint16_t targetNodeId, bool queueIfAsleep = true) {
        const uint8_t action = 2u;
        return sendCommand(targetNodeId, proto::SYS_CMD_SWITCH, action, queueIfAsleep);
    }

    DeliveryStatus sendDisplayText(const char* targetName, const char* text, bool queueIfAsleep = true) {
        const size_t len = text ? strlen(text) : 0u;
        return sendCommand(targetName, proto::SYS_CMD_TEXT, text, len, queueIfAsleep);
    }

    DeliveryStatus sendDisplayText(uint16_t targetNodeId, const char* text, bool queueIfAsleep = true) {
        const size_t len = text ? strlen(text) : 0u;
        return sendCommand(targetNodeId, proto::SYS_CMD_TEXT, text, len, queueIfAsleep);
    }

    DeliveryStatus setValue(const char* targetName, float value, bool queueIfAsleep = true) {
        uint8_t buf[4];
        uint32_t bits = 0;
        memcpy(&bits, &value, sizeof(bits));
        proto::writeU32LE(buf, bits);
        return sendCommand(targetName, proto::SYS_CMD_VALUE, buf, sizeof(buf), queueIfAsleep);
    }

    DeliveryStatus setValue(uint16_t targetNodeId, float value, bool queueIfAsleep = true) {
        uint8_t buf[4];
        uint32_t bits = 0;
        memcpy(&bits, &value, sizeof(bits));
        proto::writeU32LE(buf, bits);
        return sendCommand(targetNodeId, proto::SYS_CMD_VALUE, buf, sizeof(buf), queueIfAsleep);
    }

    DeliveryStatus setPin(const char* targetName, uint8_t pin, uint8_t level, bool queueIfAsleep = true) {
        const uint8_t buf[2] = {pin, level ? static_cast<uint8_t>(1u) : static_cast<uint8_t>(0u)};
        return sendCommand(targetName, proto::SYS_CMD_PIN, buf, sizeof(buf), queueIfAsleep);
    }

    DeliveryStatus setPin(uint16_t targetNodeId, uint8_t pin, uint8_t level, bool queueIfAsleep = true) {
        const uint8_t buf[2] = {pin, level ? static_cast<uint8_t>(1u) : static_cast<uint8_t>(0u)};
        return sendCommand(targetNodeId, proto::SYS_CMD_PIN, buf, sizeof(buf), queueIfAsleep);
    }

    DeliveryStatus setSleepSeconds(const char* targetName, uint32_t seconds, bool queueIfAsleep = true) {
        uint8_t buf[4];
        proto::writeU32LE(buf, seconds * 1000UL);
        return sendCommand(targetName, proto::SYS_CMD_SLEEP_MS, buf, sizeof(buf), queueIfAsleep);
    }

    DeliveryStatus setSleepSeconds(uint16_t targetNodeId, uint32_t seconds, bool queueIfAsleep = true) {
        uint8_t buf[4];
        proto::writeU32LE(buf, seconds * 1000UL);
        return sendCommand(targetNodeId, proto::SYS_CMD_SLEEP_MS, buf, sizeof(buf), queueIfAsleep);
    }

    // =========================================================================
    // 1-Line Hardware Bindings, Simple Callbacks & Loop Timers
    // =========================================================================

    void bindPin(int pin, bool activeLow = false, bool initialOn = false) {
        boundPin_ = pin;
        boundPinActiveLow_ = activeLow;
        switchState_ = initialOn;
#if defined(ARDUINO)
        if (pin >= 0) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, (switchState_ ^ boundPinActiveLow_) ? HIGH : LOW);
        }
#endif
    }

    void allowRemotePinControl(bool allow = true) {
        allowRemotePin_ = allow;
    }

    void keepAwakeWhenOn(bool enable = true) {
        keepAwakeOnSwitch_ = enable;
    }

    bool getSwitchState() const {
        return switchState_;
    }

    void bindButtonToggle(int buttonPin, const char* targetNodeName, bool activeLow = true) {
        boundButtonPin_ = buttonPin;
        boundButtonActiveLow_ = activeLow;
        memset(boundButtonTarget_, 0, sizeof(boundButtonTarget_));
        if (targetNodeName) {
            strncpy(boundButtonTarget_, targetNodeName, APN_MAX_NODE_NAME_LEN - 1);
        }
#if defined(ARDUINO)
        if (buttonPin >= 0) {
            pinMode(buttonPin, activeLow ? INPUT_PULLUP : INPUT);
            boundButtonLastRaw_ = (digitalRead(buttonPin) == HIGH);
        }
#endif
        boundButtonLastChangeMs_ = hal::millis();
    }

    void onCommand(const CommandCallback& cb) { userCmdCb_ = cb; }
    void onSwitch(const SwitchCallback& cb) { switchCb_ = cb; }
    void onText(const TextCallback& cb) { textCb_ = cb; }
    void onValue(const ValueCallback& cb) { valueCb_ = cb; }

    void onJson(const JsonCallback& cb) {
        jsonCb_ = cb;
        if (jsonCb_) {
            setUplinkQueueEnabled(true);
        }
    }

    void onMetric(const MetricCallback& cb) {
        metricCb_ = cb;
        if (metricCb_) {
            setUplinkQueueEnabled(true);
        }
    }

    /**
     * Built-in non-blocking loop timer (supports up to 4 independent timers).
     * Example: if (net.everySeconds(10)) { net.reading().temperature(23.1).send(); }
     */
    bool everyMs(uint32_t intervalMs, uint8_t timerId = 0, bool runFirstImmediately = true) {
        const uint32_t now = hal::millis();
        for (size_t i = 0; i < 4u; ++i) {
            if (timers_[i].inUse && timers_[i].id == timerId && timers_[i].intervalMs == intervalMs) {
                if ((now - timers_[i].lastMs) >= intervalMs) {
                    timers_[i].lastMs = now;
                    return true;
                }
                return false;
            }
        }
        for (size_t i = 0; i < 4u; ++i) {
            if (!timers_[i].inUse) {
                timers_[i].inUse = true;
                timers_[i].id = timerId;
                timers_[i].intervalMs = intervalMs;
                timers_[i].lastMs = now;
                return runFirstImmediately;
            }
        }
        return false;
    }

    bool everySeconds(uint32_t seconds, uint8_t timerId = 0, bool runFirstImmediately = true) {
        return everyMs(seconds * 1000UL, timerId, runFirstImmediately);
    }

    // =========================================================================
    // 1-Line Cloud / Database / Home Assistant Auto-Uploaders (ESP32 / ESP8266)
    // =========================================================================

    void sendToWebhook(const char* url,
                       const char* bearerToken = nullptr,
                       uint32_t flushIntervalMs = 5000) {
        setUplinkQueueEnabled(true);
        httpUploader_.configureWebhook(url, bearerToken, flushIntervalMs);
    }

    void sendToInfluxDB(const char* writeUrl,
                        const char* token = nullptr,
                        const char* measurement = "espnow_sensors",
                        uint32_t flushIntervalMs = 5000) {
        setUplinkQueueEnabled(true);
        httpUploader_.configureInfluxDB(writeUrl, token, measurement, flushIntervalMs);
    }

    void sendToHomeAssistantWebhook(const char* webhookUrl,
                                    uint32_t flushIntervalMs = 2000) {
        setUplinkQueueEnabled(true);
        httpUploader_.configureHomeAssistantWebhook(webhookUrl, flushIntervalMs);
    }

    // =========================================================================
    // Explicit Full-Control Starters & WiFi / RTOS Gateway Methods
    // =========================================================================

    bool begin(const Config& cfg) {
        activeTransport_ = hal::defaultTransport();
        return Engine::begin(cfg, activeTransport_, hal::defaultStorage());
    }

    bool beginHub(const char* networkName,
                  uint8_t channel = 1,
                  const char* hubName = "hub",
                  ITransport* transport = nullptr,
                  IStorage* storage = nullptr) {
        Config cfg;
        cfg.role = ROLE_HUB;
        cfg.nodeId = APN_HUB_NODE_ID;
        cfg.channel = channel;
        cfg.enableUplinkQueue = (jsonCb_ || metricCb_ || httpUploader_.isActive());
        cfg.setNetworkName(networkName);
        cfg.setNodeName(hubName ? hubName : "hub");
        activeTransport_ = transport ? transport : hal::defaultTransport();
        return Engine::begin(
            cfg,
            activeTransport_,
            storage ? storage : hal::defaultStorage());
    }

    bool beginGatewayHub(const char* networkName,
                         const char* hubName = "gateway-hub",
                         uint8_t fallbackChannel = 1,
                         bool startAsyncTaskOnEsp32 = true,
                         ITransport* transport = nullptr,
                         IStorage* storage = nullptr) {
        Config cfg;
        cfg.role = ROLE_HUB;
        cfg.nodeId = APN_HUB_NODE_ID;
        cfg.channel = isWiFiConnected() ? 0u : fallbackChannel;
        cfg.wifiCoexistence = true;
        cfg.enableUplinkQueue = true;
        cfg.ackBeforeCallback = true;
        cfg.setNetworkName(networkName);
        cfg.setNodeName(hubName ? hubName : "gateway-hub");

        activeTransport_ = transport ? transport : hal::defaultTransport();
        const bool ok = Engine::begin(
            cfg,
            activeTransport_,
            storage ? storage : hal::defaultStorage());
        if (ok && startAsyncTaskOnEsp32) {
            startBackgroundTask();
        }
        return ok;
    }

    bool beginNode(const char* networkName,
                   const char* nodeName = nullptr,
                   ITransport* transport = nullptr,
                   IStorage* storage = nullptr) {
        Config cfg;
        cfg.role = ROLE_NODE;
        cfg.capabilities = CAP_ALWAYS_ON;
        cfg.setNetworkName(networkName);
        cfg.setNodeName(nodeName);
        activeTransport_ = transport ? transport : hal::defaultTransport();
        return Engine::begin(
            cfg,
            activeTransport_,
            storage ? storage : hal::defaultStorage());
    }

    bool beginSleepyNode(const char* networkName,
                         const char* nodeName = nullptr,
                         uint32_t wakeIntervalMs = 0,
                         ITransport* transport = nullptr,
                         IStorage* storage = nullptr) {
        Config cfg;
        cfg.role = ROLE_SLEEPY_NODE;
        cfg.capabilities = CAP_SENSOR;
        cfg.wakeIntervalMs = wakeIntervalMs;
        cfg.setNetworkName(networkName);
        cfg.setNodeName(nodeName);
        activeTransport_ = transport ? transport : hal::defaultTransport();
        return Engine::begin(
            cfg,
            activeTransport_,
            storage ? storage : hal::defaultStorage());
    }

    void end() {
        stopBackgroundTask();
        Engine::end();
    }

    void update() {
        maintainWiFi();
        Engine::update();
        pollBoundButton();
        pumpEasyUplink();
    }

    bool connectWiFi(const char* ssid,
                     const char* password,
                     uint32_t initialTimeoutMs = 10000,
                     uint32_t retryIntervalMs = 20000,
                     uint32_t retryWindowMs = 4000) {
        wifiSsid_ = ssid;
        wifiPass_ = password;
        wifiRetryIntervalMs_ = retryIntervalMs;
        wifiRetryWindowMs_ = retryWindowMs;
        wifiManaged_ = (ssid != nullptr && ssid[0] != '\0');
        wifiConnecting_ = false;

#if !defined(APN_NO_PLATFORM_TRANSPORT) && \
    (defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(APN_HAS_ARDUINO_UDP_TRANSPORT))
        if (!wifiManaged_) {
            return false;
        }
#if defined(ARDUINO_ARCH_ESP32)
        WiFi.persistent(false);
        WiFi.setAutoReconnect(false);
        if (WiFi.getMode() == WIFI_OFF || WiFi.getMode() == WIFI_MODE_NULL) {
            WiFi.mode(WIFI_STA);
        } else if (WiFi.getMode() == WIFI_AP) {
            WiFi.mode(WIFI_AP_STA);
        }
        esp_wifi_set_ps(WIFI_PS_NONE);
#elif defined(ARDUINO_ARCH_ESP8266)
        WiFi.persistent(false);
        WiFi.setAutoReconnect(false);
        if (WiFi.getMode() == WIFI_OFF) {
            WiFi.mode(WIFI_STA);
        } else if (WiFi.getMode() == WIFI_AP) {
            WiFi.mode(WIFI_AP_STA);
        }
        wifi_set_sleep_type(NONE_SLEEP_T);
#endif
        WiFi.begin(ssid, password);
        const uint32_t startMs = hal::millis();
        while (WiFi.status() != WL_CONNECTED && (hal::millis() - startMs) < initialTimeoutMs) {
            Engine::update();
            hal::delayMs(20);
        }

        if (WiFi.status() == WL_CONNECTED) {
            wifiLastAttemptMs_ = hal::millis();
            return true;
        }

#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266)
        WiFi.disconnect(false);
        if (activeTransport_) {
            activeTransport_->setChannel(getChannel());
        }
#endif
        wifiLastAttemptMs_ = hal::millis();
        return false;
#else
        (void)initialTimeoutMs;
        return false;
#endif
    }

    void maintainWiFi() {
#if !defined(APN_NO_PLATFORM_TRANSPORT) && (defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266))
        if (!wifiManaged_ || !wifiSsid_) {
            return;
        }
        if (WiFi.status() == WL_CONNECTED) {
            wifiConnecting_ = false;
            return;
        }

        const uint32_t now = hal::millis();
        if (!wifiConnecting_) {
            if ((now - wifiLastAttemptMs_) >= wifiRetryIntervalMs_) {
                wifiConnecting_ = true;
                wifiLastAttemptMs_ = now;
                WiFi.begin(wifiSsid_, wifiPass_);
            }
        } else {
            if ((now - wifiLastAttemptMs_) >= wifiRetryWindowMs_) {
                wifiConnecting_ = false;
                wifiLastAttemptMs_ = now;
                WiFi.disconnect(false);
                if (activeTransport_) {
                    activeTransport_->setChannel(getChannel());
                }
            }
        }
#endif
    }

    bool isWiFiConnected() const {
#if !defined(APN_NO_PLATFORM_TRANSPORT) && \
    (defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(APN_HAS_ARDUINO_UDP_TRANSPORT))
        return WiFi.status() == WL_CONNECTED;
#else
        return false;
#endif
    }

    bool startBackgroundTask(uint32_t intervalMs = 2, int coreId = 0) {
#if !defined(APN_NO_PLATFORM_TRANSPORT) && defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)
        if (!bgPump_.ensureMutex()) {
            return false;
        }
        setLockCallbacks(&Esp32BackgroundPump::lockCallback,
                         &Esp32BackgroundPump::unlockCallback,
                         &bgPump_);
        return bgPump_.start(&Network::bgTick, this, intervalMs, coreId);
#else
        (void)intervalMs;
        (void)coreId;
        return false;
#endif
    }

    void stopBackgroundTask() {
#if !defined(APN_NO_PLATFORM_TRANSPORT) && defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)
        bgPump_.stop();
        setLockCallbacks(nullptr, nullptr, nullptr);
#endif
    }

    bool isBackgroundTaskRunning() const {
#if !defined(APN_NO_PLATFORM_TRANSPORT) && defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)
        return bgPump_.isRunning();
#else
        return false;
#endif
    }

private:
    struct TimerSlot {
        bool inUse;
        uint8_t id;
        uint32_t intervalMs;
        uint32_t lastMs;
    };

    void dispatchCommand(const PacketInfo& info,
                         uint8_t cmdId,
                         const uint8_t* payload,
                         size_t len) {
        if (cmdId == proto::SYS_CMD_SWITCH && payload && len >= 1u) {
            const uint8_t action = payload[0];
            if (action == 0u) {
                switchState_ = false;
            } else if (action == 1u) {
                switchState_ = true;
            } else {
                switchState_ = !switchState_;
            }
#if defined(ARDUINO)
            if (boundPin_ >= 0) {
                digitalWrite(boundPin_, (switchState_ ^ boundPinActiveLow_) ? HIGH : LOW);
            }
#endif
            if (keepAwakeOnSwitch_) {
                if (switchState_) {
                    preventSleep();
                } else {
                    allowSleep();
                }
            }
            if (switchCb_) {
                switchCb_(switchState_);
            }
        } else if (cmdId == proto::SYS_CMD_TEXT) {
            if (textCb_) {
                char textBuf[APN_MAX_PAYLOAD_SIZE];
                const size_t copyLen = (len < sizeof(textBuf) - 1u) ? len : (sizeof(textBuf) - 1u);
                if (copyLen > 0u && payload) {
                    memcpy(textBuf, payload, copyLen);
                }
                textBuf[copyLen] = '\0';
                textCb_(textBuf);
            }
        } else if (cmdId == proto::SYS_CMD_VALUE && payload && len >= 4u) {
            if (valueCb_) {
                const uint32_t bits = proto::readU32LE(payload);
                float val = 0.0f;
                memcpy(&val, &bits, sizeof(val));
                valueCb_(val);
            }
        } else if (cmdId == proto::SYS_CMD_PIN && payload && len >= 2u) {
#if defined(ARDUINO)
            if (allowRemotePin_) {
                pinMode(payload[0], OUTPUT);
                digitalWrite(payload[0], payload[1] ? HIGH : LOW);
            }
#endif
        } else if (cmdId == proto::SYS_CMD_SLEEP_MS && payload && len >= 4u) {
            const uint32_t ms = proto::readU32LE(payload);
            if (ms >= 1000u) {
                setSleepOverrideMs(ms);
            }
        }

        if (userCmdCb_) {
            userCmdCb_(info, cmdId, payload, len);
        }
    }

    void pollBoundButton() {
#if defined(ARDUINO)
        if (boundButtonPin_ < 0 || !boundButtonTarget_[0]) {
            return;
        }
        const bool rawHigh = (digitalRead(boundButtonPin_) == HIGH);
        const uint32_t now = hal::millis();
        if (rawHigh != boundButtonLastRaw_ && (now - boundButtonLastChangeMs_) >= 40u) {
            boundButtonLastChangeMs_ = now;
            boundButtonLastRaw_ = rawHigh;
            const bool pressed = boundButtonActiveLow_ ? (!rawHigh) : rawHigh;
            if (pressed) {
                toggle(boundButtonTarget_);
            }
        }
#endif
    }

    void pumpEasyUplink() {
        if (httpUploader_.isActive()) {
            httpUploader_.pump(*this, isWiFiConnected());
            return;
        }

        if (!jsonCb_ && !metricCb_) {
            return;
        }

        UplinkPacket pkt;
        while (popUplink(pkt)) {
            if (metricCb_) {
                TelemetryView tv;
                if (parseTelemetry(pkt.payload, pkt.payloadLen, tv)) {
                    const char* name = pkt.nodeName[0] ? pkt.nodeName : "unnamed";
                    for (size_t i = 0; i < tv.count; ++i) {
                        float val = 0.0f;
                        if (tv.metrics[i].kind == VAL_FLOAT) {
                            val = tv.metrics[i].floatVal;
                        } else if (tv.metrics[i].kind == VAL_INT) {
                            val = static_cast<float>(tv.metrics[i].intVal);
                        } else {
                            val = tv.metrics[i].boolVal ? 1.0f : 0.0f;
                        }
                        metricCb_(name, tv.metrics[i].key, val);
                    }
                }
            }
            if (jsonCb_) {
                char jsonBuf[384];
                if (formatJson(jsonBuf, sizeof(jsonBuf), pkt) > 0u) {
                    jsonCb_(jsonBuf);
                }
            }
        }
    }

#if !defined(APN_NO_PLATFORM_TRANSPORT) && defined(ARDUINO_ARCH_ESP32) && !defined(APN_FORCE_UDP_TRANSPORT)
    static void bgTick(void* ctx) {
        Network* self = static_cast<Network*>(ctx);
        if (self) {
            self->Engine::update();
        }
    }

    Esp32BackgroundPump bgPump_;
#endif

    ITransport* activeTransport_;
    const char* easyNetworkName_;

    bool wifiManaged_;
    bool wifiConnecting_;
    const char* wifiSsid_;
    const char* wifiPass_;
    uint32_t wifiRetryIntervalMs_;
    uint32_t wifiRetryWindowMs_;
    uint32_t wifiLastAttemptMs_;

    bool switchState_;
    int boundPin_;
    bool boundPinActiveLow_;
    bool allowRemotePin_;
    bool keepAwakeOnSwitch_;

    int boundButtonPin_;
    bool boundButtonActiveLow_;
    bool boundButtonLastRaw_;
    uint32_t boundButtonLastChangeMs_;
    char boundButtonTarget_[APN_MAX_NODE_NAME_LEN];

    TimerSlot timers_[4];
    EasyHttpUploader httpUploader_;

    CommandCallback userCmdCb_;
    SwitchCallback switchCb_;
    TextCallback textCb_;
    ValueCallback valueCb_;
    JsonCallback jsonCb_;
    MetricCallback metricCb_;
};

inline bool ReadingBuilder::send(bool requireAck) {
    return net_.sendTelemetry(t_, requireAck);
}

inline bool ReadingBuilder::sendAndSleep(uint32_t defaultSeconds) {
    const bool ok = send(true);
    net_.sleepSeconds(defaultSeconds);
    return ok;
}

inline bool ReadingBuilder::sendAndSleepMs(uint32_t defaultMs) {
    const bool ok = send(true);
    const uint32_t ov = net_.getSleepOverrideMs();
    net_.deepSleep((ov > 0u) ? ov : defaultMs);
    return ok;
}

}  // namespace apn

#include "AutoPairingEasyHaMqtt.h"

namespace apn {
typedef HomeAssistantMqttBridge<Network> HomeAssistantMqtt;
}  // namespace apn

typedef apn::Network AutoPairingNetwork;
