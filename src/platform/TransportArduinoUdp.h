#pragma once

#if defined(ARDUINO) && !defined(APN_NO_UDP_TRANSPORT)

#if defined(APN_WIFI_HEADER)
#include APN_WIFI_HEADER
#define APN_INTERNAL_HAS_WIFI 1
#elif defined(ARDUINO_ARCH_ESP8266)
#include <ESP8266WiFi.h>
#define APN_INTERNAL_HAS_WIFI 1
#elif defined(ARDUINO_ARCH_ESP32)
#include <WiFi.h>
#define APN_INTERNAL_HAS_WIFI 1
#elif defined(__has_include)
#if __has_include(<WiFiS3.h>)
#include <WiFiS3.h>
#define APN_INTERNAL_HAS_WIFI 1
#elif __has_include(<WiFiNINA.h>)
#include <WiFiNINA.h>
#define APN_INTERNAL_HAS_WIFI 1
#elif __has_include(<WiFi101.h>)
#include <WiFi101.h>
#define APN_INTERNAL_HAS_WIFI 1
#elif __has_include(<WiFi.h>)
#include <WiFi.h>
#define APN_INTERNAL_HAS_WIFI 1
#endif
#endif

#if defined(APN_INTERNAL_HAS_WIFI)

#if defined(APN_UDP_HEADER)
#include APN_UDP_HEADER
#define APN_INTERNAL_HAS_UDP 1
#elif defined(__has_include)
#if __has_include(<WiFiUdp.h>)
#include <WiFiUdp.h>
#define APN_INTERNAL_HAS_UDP 1
#elif __has_include(<WiFiUDP.h>)
#include <WiFiUDP.h>
#define APN_INTERNAL_HAS_UDP 1
#endif
#else
#include <WiFiUdp.h>
#define APN_INTERNAL_HAS_UDP 1
#endif

#if defined(APN_INTERNAL_HAS_UDP)
#define APN_HAS_ARDUINO_UDP_TRANSPORT 1

#if defined(__has_include)
#if __has_include(<EEPROM.h>)
#include <EEPROM.h>
#define APN_UDP_HAS_EEPROM 1
#endif
#endif

#include <Arduino.h>
#include <string.h>

#include "../AutoPairingStorage.h"
#include "../AutoPairingTransport.h"

namespace apn {

class StorageArduinoUdp : public IStorage {
public:
    explicit StorageArduinoUdp(int eepromOffset = 0)
        : eepromOffset_(eepromOffset), hasRtc_(false) {}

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
#if defined(APN_UDP_HAS_EEPROM)
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_RP2040)
        EEPROM.begin(eepromOffset_ + static_cast<int>(sizeof(PersistedPairingState)));
#endif
        EEPROM.get(eepromOffset_, out);
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_RP2040)
        EEPROM.end();
#endif
        return true;
#else
        (void)out;
        return false;
#endif
    }

    bool saveFlash(const PersistedPairingState& in) override {
#if defined(APN_UDP_HAS_EEPROM)
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_RP2040)
        EEPROM.begin(eepromOffset_ + static_cast<int>(sizeof(PersistedPairingState)));
#endif
        EEPROM.put(eepromOffset_, in);
        bool ok = true;
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_ESP8266) || defined(ARDUINO_ARCH_RP2040)
        ok = EEPROM.commit();
        EEPROM.end();
#endif
        return ok;
#else
        (void)in;
        return false;
#endif
    }

    void clearFlash() override {
#if defined(APN_UDP_HAS_EEPROM)
        PersistedPairingState empty;
        empty.magic = 0;
        saveFlash(empty);
#endif
    }

private:
    int eepromOffset_;
    PersistedPairingState rtc_;
    bool hasRtc_;
};

/**
 * WiFi UDP transport for Arduino WiFi boards (UNO R4 WiFi, Nano 33 IoT,
 * MKR WiFi 1010, RP2040 Pico W, Portenta, or ESP32/ESP8266 on a shared LAN).
 * Encodes IPv4 + UDP port directly into the 6-byte endpoint address:
 * [ip0, ip1, ip2, ip3, portHi, portLo].
 */
class TransportArduinoUdp : public ITransport {
public:
    explicit TransportArduinoUdp(uint16_t port = APN_DEFAULT_UDP_PORT)
        : port_(port), channel_(1), started_(false) {
        memset(localMac_, 0, sizeof(localMac_));
    }

    void setPort(uint16_t port) { port_ = port; }
    uint16_t getPort() const { return port_; }

    bool begin(const Config& cfg) override {
        end();
        channel_ = (cfg.channel >= 1u) ? cfg.channel : 1u;

        if (!udp_.begin(port_)) {
            return false;
        }

        const IPAddress ip = WiFi.localIP();
        localMac_[0] = ip[0];
        localMac_[1] = ip[1];
        localMac_[2] = ip[2];
        localMac_[3] = ip[3];
        localMac_[4] = static_cast<uint8_t>((port_ >> 8) & 0xFFu);
        localMac_[5] = static_cast<uint8_t>(port_ & 0xFFu);
        started_ = true;
        return true;
    }

    void end() override {
        if (started_) {
            udp_.stop();
            started_ = false;
        }
    }

    bool setChannel(uint8_t channel) override {
        channel_ = channel;
        return true;
    }

    uint8_t getChannel() const override {
        return channel_;
    }

    void getLocalMac(uint8_t outMac[6]) const override {
        memcpy(outMac, localMac_, 6);
    }

    bool addPeer(const uint8_t mac[6], uint8_t channel, bool encrypt) override {
        (void)mac;
        (void)channel;
        (void)encrypt;
        return true;
    }

    bool supportsChannelScan() const override {
        return false;
    }

    bool send(const uint8_t dstMac[6],
              const uint8_t* data,
              size_t len,
              bool waitTxAck = false) override {
        (void)waitTxAck;
        if (!started_ || !data || len == 0 || len > APN_MAX_FRAME_SIZE) {
            return false;
        }

        IPAddress targetIp;
        uint16_t targetPort = port_;

        if (isBroadcastMac(dstMac)) {
            targetIp = computeBroadcastIp();
            targetPort = port_;
        } else {
            targetIp = IPAddress(dstMac[0], dstMac[1], dstMac[2], dstMac[3]);
            targetPort = static_cast<uint16_t>((static_cast<uint16_t>(dstMac[4]) << 8) | dstMac[5]);
            if (targetPort == 0u) {
                targetPort = port_;
            }
        }

        if (udp_.beginPacket(targetIp, targetPort) == 0) {
            return false;
        }
        const size_t written = udp_.write(data, len);
        if (written != len) {
            return false;
        }
        return udp_.endPacket() == 1;
    }

    void poll() override {
        if (!started_) {
            return;
        }
        for (;;) {
            const int pktSize = udp_.parsePacket();
            if (pktSize <= 0) {
                break;
            }
            uint8_t buf[APN_MAX_FRAME_SIZE];
            const int toRead = (pktSize > static_cast<int>(sizeof(buf)))
                                   ? static_cast<int>(sizeof(buf))
                                   : pktSize;
            const int n = udp_.read(buf, toRead);
            if (pktSize > toRead) {
                udp_.flush();
            }
            if (n <= 0) {
                continue;
            }

            const IPAddress rip = udp_.remoteIP();
            const uint16_t rport = static_cast<uint16_t>(udp_.remotePort());
            uint8_t srcMac[6];
            srcMac[0] = rip[0];
            srcMac[1] = rip[1];
            srcMac[2] = rip[2];
            srcMac[3] = rip[3];
            srcMac[4] = static_cast<uint8_t>((rport >> 8) & 0xFFu);
            srcMac[5] = static_cast<uint8_t>(rport & 0xFFu);

            deliverRx(srcMac, buf, static_cast<size_t>(n), 0);
        }
    }

private:
    static bool isBroadcastMac(const uint8_t mac[6]) {
        for (int i = 0; i < 6; ++i) {
            if (mac[i] != 0xFFu) return false;
        }
        return true;
    }

    IPAddress computeBroadcastIp() const {
        const IPAddress ip = WiFi.localIP();
        const IPAddress mask = WiFi.subnetMask();
        if (mask[0] == 0 && mask[1] == 0 && mask[2] == 0 && mask[3] == 0) {
            return IPAddress(255, 255, 255, 255);
        }
        return IPAddress(static_cast<uint8_t>(ip[0] | (~mask[0])),
                         static_cast<uint8_t>(ip[1] | (~mask[1])),
                         static_cast<uint8_t>(ip[2] | (~mask[2])),
                         static_cast<uint8_t>(ip[3] | (~mask[3])));
    }

    WiFiUDP udp_;
    uint16_t port_;
    uint8_t localMac_[6];
    uint8_t channel_;
    bool started_;
};

}  // namespace apn

#endif  // APN_INTERNAL_HAS_UDP
#endif  // APN_INTERNAL_HAS_WIFI
#endif  // ARDUINO && !APN_NO_UDP_TRANSPORT
