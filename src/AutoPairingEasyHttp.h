#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "AutoPairingEngine.h"
#include "AutoPairingTelemetry.h"
#include "platform/PlatformHal.h"

#if !defined(APN_NO_HTTP_UPLINK) && !defined(APN_NO_PLATFORM_TRANSPORT)
#if defined(ARDUINO_ARCH_ESP32) && defined(__has_include)
#if __has_include(<HTTPClient.h>)
#include <HTTPClient.h>
#include <WiFiClient.h>
#define APN_HAS_EASY_HTTP 1
#if __has_include(<WiFiClientSecure.h>)
#include <WiFiClientSecure.h>
#define APN_HAS_EASY_HTTPS 1
#endif
#endif
#elif defined(ARDUINO_ARCH_ESP8266) && defined(__has_include)
#if __has_include(<ESP8266HTTPClient.h>)
#include <ESP8266HTTPClient.h>
#include <WiFiClient.h>
#define APN_HAS_EASY_HTTP 1
#endif
#endif
#endif

namespace apn {

/**
 * Built-in zero-dependency HTTP/HTTPS batch uploader for ESP32 & ESP8266.
 * Automatically drains the Hub UplinkQueue on the main loop() thread into
 * JSON Webhooks, InfluxDB Line Protocol, or Home Assistant Webhooks.
 */
class EasyHttpUploader {
public:
    enum Mode {
        MODE_NONE = 0,
        MODE_WEBHOOK_JSON_BATCH = 1,
        MODE_INFLUXDB = 2,
        MODE_HA_WEBHOOK = 3
    };

    EasyHttpUploader()
        : mode_(MODE_NONE),
          url_(nullptr),
          token_(nullptr),
          measurement_("espnow_sensors"),
          flushIntervalMs_(5000),
          lastFlushMs_(0),
          pendingLen_(0),
          failCount_(0) {
        bodyBuf_[0] = '\0';
    }

    void disable() {
        mode_ = MODE_NONE;
        pendingLen_ = 0;
        failCount_ = 0;
    }

    void configureWebhook(const char* url,
                          const char* bearerToken = nullptr,
                          uint32_t flushIntervalMs = 5000) {
        mode_ = (url && url[0]) ? MODE_WEBHOOK_JSON_BATCH : MODE_NONE;
        url_ = url;
        token_ = bearerToken;
        flushIntervalMs_ = flushIntervalMs;
        pendingLen_ = 0;
        failCount_ = 0;
    }

    void configureInfluxDB(const char* writeUrl,
                           const char* token = nullptr,
                           const char* measurement = "espnow_sensors",
                           uint32_t flushIntervalMs = 5000) {
        mode_ = (writeUrl && writeUrl[0]) ? MODE_INFLUXDB : MODE_NONE;
        url_ = writeUrl;
        token_ = token;
        measurement_ = (measurement && measurement[0]) ? measurement : "espnow_sensors";
        flushIntervalMs_ = flushIntervalMs;
        pendingLen_ = 0;
        failCount_ = 0;
    }

    void configureHomeAssistantWebhook(const char* webhookUrl,
                                       uint32_t flushIntervalMs = 2000) {
        mode_ = (webhookUrl && webhookUrl[0]) ? MODE_HA_WEBHOOK : MODE_NONE;
        url_ = webhookUrl;
        token_ = nullptr;
        flushIntervalMs_ = flushIntervalMs;
        pendingLen_ = 0;
        failCount_ = 0;
    }

    bool isActive() const {
        return mode_ != MODE_NONE && url_ != nullptr && url_[0] != '\0';
    }

    bool pump(Engine& eng, bool wifiConnected) {
        if (!isActive() || !wifiConnected) {
            return false;
        }
        if (pendingLen_ == 0u && eng.uplinkCount() == 0u) {
            return false;
        }

        const uint32_t now = hal::millis();
        const bool dueByTime = (now - lastFlushMs_) >= flushIntervalMs_;
        const bool dueBySize = (pendingLen_ == 0u && eng.uplinkCount() >= 8u);
        if (!dueByTime && !dueBySize) {
            return false;
        }
        lastFlushMs_ = now;

        if (pendingLen_ == 0u) {
            buildPendingBody(eng);
            if (pendingLen_ == 0u) {
                return false;
            }
        }

        const char* contentType = (mode_ == MODE_INFLUXDB)
                                      ? "text/plain; charset=utf-8"
                                      : "application/json";
        if (postHttp(contentType, bodyBuf_, pendingLen_)) {
            pendingLen_ = 0u;
            failCount_ = 0u;
            return true;
        }

        if (++failCount_ >= 3u) {
            pendingLen_ = 0u;
            failCount_ = 0u;
        }
        return false;
    }

private:
    void buildPendingBody(Engine& eng) {
        pendingLen_ = 0u;
        bodyBuf_[0] = '\0';

        if (mode_ == MODE_WEBHOOK_JSON_BATCH) {
            pendingLen_ = formatJsonBatch(bodyBuf_, sizeof(bodyBuf_), eng, 10u);
        } else if (mode_ == MODE_HA_WEBHOOK) {
            UplinkPacket pkt;
            if (eng.popUplink(pkt)) {
                pendingLen_ = formatJson(bodyBuf_, sizeof(bodyBuf_), pkt);
            }
        } else if (mode_ == MODE_INFLUXDB) {
            size_t pos = 0u;
            UplinkPacket pkt;
            while (eng.peekUplink(pkt)) {
                char line[256];
                const size_t lineLen = formatInfluxLine(line, sizeof(line), measurement_, pkt);
                if (lineLen == 0u || pos + lineLen + 2u >= sizeof(bodyBuf_)) {
                    break;
                }
                memcpy(bodyBuf_ + pos, line, lineLen);
                pos += lineLen;
                bodyBuf_[pos++] = '\n';
                bodyBuf_[pos] = '\0';
                eng.dropUplink();
            }
            pendingLen_ = pos;
        }
    }

    bool postHttp(const char* contentType, const char* body, size_t len) {
#if defined(APN_HAS_EASY_HTTP)
        if (!url_ || !body || len == 0u) {
            return false;
        }
        HTTPClient http;
        bool begun = false;
#if defined(APN_HAS_EASY_HTTPS)
        WiFiClientSecure secureClient;
        WiFiClient plainClient;
        if (strncmp(url_, "https://", 8) == 0) {
            secureClient.setInsecure();
            begun = http.begin(secureClient, url_);
        } else {
            begun = http.begin(plainClient, url_);
        }
#else
        WiFiClient plainClient;
        begun = http.begin(plainClient, url_);
#endif
        if (!begun) {
            return false;
        }
        http.addHeader("Content-Type", contentType);
        if (token_ && token_[0]) {
            char authBuf[160];
            const char* prefix = (mode_ == MODE_INFLUXDB) ? "Token " : "Bearer ";
            snprintf(authBuf, sizeof(authBuf), "%s%s", prefix, token_);
            http.addHeader("Authorization", authBuf);
        }
        const int code = http.POST(
            reinterpret_cast<uint8_t*>(const_cast<char*>(body)), len);
        http.end();
        return code >= 200 && code < 300;
#else
        (void)contentType;
        (void)body;
        (void)len;
        return false;
#endif
    }

    Mode mode_;
    const char* url_;
    const char* token_;
    const char* measurement_;
    uint32_t flushIntervalMs_;
    uint32_t lastFlushMs_;
    char bodyBuf_[1024];
    size_t pendingLen_;
    uint8_t failCount_;
};

}  // namespace apn
