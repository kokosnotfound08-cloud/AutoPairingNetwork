#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "AutoPairingConfig.h"
#include "AutoPairingProtocol.h"
#include "AutoPairingTypes.h"

namespace apn {

static const uint8_t TELEMETRY_MAGIC = 0x7Eu;
static const uint8_t TELEMETRY_VERSION = 0x01u;

enum MetricType {
    METRIC_TEMPERATURE = 0x01,   // float (C)
    METRIC_HUMIDITY = 0x02,      // float (%)
    METRIC_PRESSURE_HPA = 0x03,  // float (hPa)
    METRIC_BATTERY_MV = 0x04,    // uint16_t (mV)
    METRIC_BATTERY_PCT = 0x05,   // uint8_t (%)
    METRIC_LUX = 0x06,           // float (lx)
    METRIC_CO2_PPM = 0x07,       // uint16_t (ppm)
    METRIC_VOLTAGE = 0x08,       // float (V)
    METRIC_CURRENT_MA = 0x09,    // float (mA)
    METRIC_POWER_W = 0x0A,       // float (W)
    METRIC_DISTANCE_CM = 0x0B,   // float (cm)
    METRIC_MOISTURE_PCT = 0x0C,  // float (%)
    METRIC_DOOR = 0x10,          // bool (binary_sensor: door)
    METRIC_MOTION = 0x11,        // bool (binary_sensor: motion)
    METRIC_SWITCH_STATE = 0x12,  // bool (binary_sensor / state)
    METRIC_CUSTOM_FLOAT = 0x40,  // keyLen(1B) + key + float(4B)
    METRIC_CUSTOM_INT = 0x41,    // keyLen(1B) + key + int32(4B)
    METRIC_CUSTOM_BOOL = 0x42    // keyLen(1B) + key + uint8(1B)
};

enum MetricValueKind {
    VAL_FLOAT = 0,
    VAL_INT = 1,
    VAL_BOOL = 2
};

struct MetricMeta {
    const char* key;
    const char* friendlyName;
    const char* unit;
    const char* haDeviceClass;
    const char* haStateClass;
    bool isBinarySensor;
    uint8_t discoveryBit;
};

inline MetricMeta getStandardMetricMeta(uint8_t type) {
    switch (type) {
        case METRIC_TEMPERATURE:
            return {"temperature", "Temperature", "°C", "temperature", "measurement", false, 0};
        case METRIC_HUMIDITY:
            return {"humidity", "Humidity", "%", "humidity", "measurement", false, 1};
        case METRIC_PRESSURE_HPA:
            return {"pressure", "Pressure", "hPa", "atmospheric_pressure", "measurement", false, 2};
        case METRIC_BATTERY_MV:
            return {"battery_mv", "Battery Voltage", "mV", "voltage", "measurement", false, 3};
        case METRIC_BATTERY_PCT:
            return {"battery", "Battery", "%", "battery", "measurement", false, 4};
        case METRIC_LUX:
            return {"illuminance", "Illuminance", "lx", "illuminance", "measurement", false, 5};
        case METRIC_CO2_PPM:
            return {"co2", "CO2", "ppm", "carbon_dioxide", "measurement", false, 6};
        case METRIC_VOLTAGE:
            return {"voltage", "Voltage", "V", "voltage", "measurement", false, 7};
        case METRIC_CURRENT_MA:
            return {"current", "Current", "mA", "current", "measurement", false, 8};
        case METRIC_POWER_W:
            return {"power", "Power", "W", "power", "measurement", false, 9};
        case METRIC_DISTANCE_CM:
            return {"distance", "Distance", "cm", "distance", "measurement", false, 10};
        case METRIC_MOISTURE_PCT:
            return {"moisture", "Moisture", "%", "moisture", "measurement", false, 11};
        case METRIC_DOOR:
            return {"door", "Door", "", "door", "", true, 12};
        case METRIC_MOTION:
            return {"motion", "Motion", "", "motion", "", true, 13};
        case METRIC_SWITCH_STATE:
            return {"switch_state", "Switch State", "", "", "", true, 14};
        default:
            return {"value", "Value", "", "", "", false, 31};
    }
}

/**
 * Compact, self-describing binary telemetry builder for sensor nodes.
 * Fits seamlessly inside a single ESP-NOW / UDP packet and auto-decodes on the
 * Gateway Hub into JSON, InfluxDB Line Protocol, or Home Assistant MQTT Discovery.
 */
class Telemetry {
public:
    Telemetry() : len_(3), count_(0) {
        clear();
    }

    void clear() {
        buf_[0] = TELEMETRY_MAGIC;
        buf_[1] = TELEMETRY_VERSION;
        buf_[2] = 0;
        len_ = 3;
        count_ = 0;
    }

    const uint8_t* data() const { return buf_; }
    size_t size() const { return len_; }
    uint8_t metricCount() const { return count_; }

    bool addTemperature(float celsius) { return addFloatMetric(METRIC_TEMPERATURE, celsius); }
    bool addHumidity(float pct) { return addFloatMetric(METRIC_HUMIDITY, pct); }
    bool addPressureHpa(float hpa) { return addFloatMetric(METRIC_PRESSURE_HPA, hpa); }
    bool addBatteryMv(uint16_t mv) { return addU16Metric(METRIC_BATTERY_MV, mv); }
    bool addBatteryPct(uint8_t pct) { return addU8Metric(METRIC_BATTERY_PCT, pct); }
    bool addLux(float lx) { return addFloatMetric(METRIC_LUX, lx); }
    bool addCo2Ppm(uint16_t ppm) { return addU16Metric(METRIC_CO2_PPM, ppm); }
    bool addVoltage(float v) { return addFloatMetric(METRIC_VOLTAGE, v); }
    bool addCurrentMa(float ma) { return addFloatMetric(METRIC_CURRENT_MA, ma); }
    bool addPowerW(float w) { return addFloatMetric(METRIC_POWER_W, w); }
    bool addDistanceCm(float cm) { return addFloatMetric(METRIC_DISTANCE_CM, cm); }
    bool addMoisturePct(float pct) { return addFloatMetric(METRIC_MOISTURE_PCT, pct); }

    bool addDoor(bool open) { return addU8Metric(METRIC_DOOR, open ? 1u : 0u); }
    bool addMotion(bool detected) { return addU8Metric(METRIC_MOTION, detected ? 1u : 0u); }
    bool addSwitchState(bool on) { return addU8Metric(METRIC_SWITCH_STATE, on ? 1u : 0u); }

    bool addCustomFloat(const char* key, float value) {
        if (!key || !key[0]) return false;
        size_t klen = strlen(key);
        if (klen > 15u) klen = 15u;
        if (len_ + 2u + klen + 4u > sizeof(buf_) || count_ >= APN_MAX_TELEMETRY_METRICS) {
            return false;
        }
        buf_[len_++] = METRIC_CUSTOM_FLOAT;
        buf_[len_++] = static_cast<uint8_t>(klen);
        memcpy(buf_ + len_, key, klen);
        len_ += klen;
        writeFloat(buf_ + len_, value);
        len_ += 4u;
        buf_[2] = ++count_;
        return true;
    }

    bool addCustomInt(const char* key, int32_t value) {
        if (!key || !key[0]) return false;
        size_t klen = strlen(key);
        if (klen > 15u) klen = 15u;
        if (len_ + 2u + klen + 4u > sizeof(buf_) || count_ >= APN_MAX_TELEMETRY_METRICS) {
            return false;
        }
        buf_[len_++] = METRIC_CUSTOM_INT;
        buf_[len_++] = static_cast<uint8_t>(klen);
        memcpy(buf_ + len_, key, klen);
        len_ += klen;
        proto::writeU32LE(buf_ + len_, static_cast<uint32_t>(value));
        len_ += 4u;
        buf_[2] = ++count_;
        return true;
    }

    bool addCustomBool(const char* key, bool value) {
        if (!key || !key[0]) return false;
        size_t klen = strlen(key);
        if (klen > 15u) klen = 15u;
        if (len_ + 2u + klen + 1u > sizeof(buf_) || count_ >= APN_MAX_TELEMETRY_METRICS) {
            return false;
        }
        buf_[len_++] = METRIC_CUSTOM_BOOL;
        buf_[len_++] = static_cast<uint8_t>(klen);
        memcpy(buf_ + len_, key, klen);
        len_ += klen;
        buf_[len_++] = value ? 1u : 0u;
        buf_[2] = ++count_;
        return true;
    }

private:
    static void writeFloat(uint8_t* dst, float v) {
        uint32_t bits = 0;
        memcpy(&bits, &v, sizeof(bits));
        proto::writeU32LE(dst, bits);
    }

    bool addFloatMetric(uint8_t type, float value) {
        if (len_ + 5u > sizeof(buf_) || count_ >= APN_MAX_TELEMETRY_METRICS) {
            return false;
        }
        buf_[len_++] = type;
        writeFloat(buf_ + len_, value);
        len_ += 4u;
        buf_[2] = ++count_;
        return true;
    }

    bool addU16Metric(uint8_t type, uint16_t value) {
        if (len_ + 3u > sizeof(buf_) || count_ >= APN_MAX_TELEMETRY_METRICS) {
            return false;
        }
        buf_[len_++] = type;
        proto::writeU16LE(buf_ + len_, value);
        len_ += 2u;
        buf_[2] = ++count_;
        return true;
    }

    bool addU8Metric(uint8_t type, uint8_t value) {
        if (len_ + 2u > sizeof(buf_) || count_ >= APN_MAX_TELEMETRY_METRICS) {
            return false;
        }
        buf_[len_++] = type;
        buf_[len_++] = value;
        buf_[2] = ++count_;
        return true;
    }

    uint8_t buf_[APN_MAX_PAYLOAD_SIZE];
    size_t len_;
    uint8_t count_;
};

struct DecodedMetric {
    uint8_t type;
    MetricValueKind kind;
    char key[16];
    float floatVal;
    int32_t intVal;
    bool boolVal;
    bool isBinarySensor;

    DecodedMetric()
        : type(0),
          kind(VAL_FLOAT),
          floatVal(0.0f),
          intVal(0),
          boolVal(false),
          isBinarySensor(false) {
        memset(key, 0, sizeof(key));
    }
};

struct TelemetryView {
    DecodedMetric metrics[APN_MAX_TELEMETRY_METRICS];
    size_t count;

    TelemetryView() : count(0) {}
};

inline bool isTelemetryPayload(const uint8_t* data, size_t len) {
    return data && len >= 3u && data[0] == TELEMETRY_MAGIC && data[1] == TELEMETRY_VERSION;
}

inline bool parseTelemetry(const uint8_t* data, size_t len, TelemetryView& out) {
    out.count = 0;
    if (!isTelemetryPayload(data, len)) {
        return false;
    }

    const uint8_t expectedCount = data[2];
    size_t pos = 3u;

    while (pos < len && out.count < APN_MAX_TELEMETRY_METRICS && out.count < expectedCount) {
        const uint8_t type = data[pos++];
        DecodedMetric& m = out.metrics[out.count];
        m = DecodedMetric();
        m.type = type;

        switch (type) {
            case METRIC_TEMPERATURE:
            case METRIC_HUMIDITY:
            case METRIC_PRESSURE_HPA:
            case METRIC_LUX:
            case METRIC_VOLTAGE:
            case METRIC_CURRENT_MA:
            case METRIC_POWER_W:
            case METRIC_DISTANCE_CM:
            case METRIC_MOISTURE_PCT: {
                if (pos + 4u > len) return false;
                const uint32_t bits = proto::readU32LE(data + pos);
                pos += 4u;
                memcpy(&m.floatVal, &bits, sizeof(float));
                m.kind = VAL_FLOAT;
                MetricMeta meta = getStandardMetricMeta(type);
                strncpy(m.key, meta.key, sizeof(m.key) - 1);
                m.isBinarySensor = meta.isBinarySensor;
                break;
            }
            case METRIC_BATTERY_MV:
            case METRIC_CO2_PPM: {
                if (pos + 2u > len) return false;
                m.intVal = static_cast<int32_t>(proto::readU16LE(data + pos));
                pos += 2u;
                m.kind = VAL_INT;
                MetricMeta meta = getStandardMetricMeta(type);
                strncpy(m.key, meta.key, sizeof(m.key) - 1);
                m.isBinarySensor = meta.isBinarySensor;
                break;
            }
            case METRIC_BATTERY_PCT: {
                if (pos + 1u > len) return false;
                m.intVal = static_cast<int32_t>(data[pos++]);
                m.kind = VAL_INT;
                MetricMeta meta = getStandardMetricMeta(type);
                strncpy(m.key, meta.key, sizeof(m.key) - 1);
                m.isBinarySensor = meta.isBinarySensor;
                break;
            }
            case METRIC_DOOR:
            case METRIC_MOTION:
            case METRIC_SWITCH_STATE: {
                if (pos + 1u > len) return false;
                m.boolVal = (data[pos++] != 0u);
                m.kind = VAL_BOOL;
                MetricMeta meta = getStandardMetricMeta(type);
                strncpy(m.key, meta.key, sizeof(m.key) - 1);
                m.isBinarySensor = true;
                break;
            }
            case METRIC_CUSTOM_FLOAT: {
                if (pos + 1u > len) return false;
                const uint8_t klen = data[pos++];
                if (klen == 0u || klen >= sizeof(m.key) || pos + klen + 4u > len) return false;
                memcpy(m.key, data + pos, klen);
                m.key[klen] = '\0';
                pos += klen;
                const uint32_t bits = proto::readU32LE(data + pos);
                pos += 4u;
                memcpy(&m.floatVal, &bits, sizeof(float));
                m.kind = VAL_FLOAT;
                break;
            }
            case METRIC_CUSTOM_INT: {
                if (pos + 1u > len) return false;
                const uint8_t klen = data[pos++];
                if (klen == 0u || klen >= sizeof(m.key) || pos + klen + 4u > len) return false;
                memcpy(m.key, data + pos, klen);
                m.key[klen] = '\0';
                pos += klen;
                m.intVal = static_cast<int32_t>(proto::readU32LE(data + pos));
                pos += 4u;
                m.kind = VAL_INT;
                break;
            }
            case METRIC_CUSTOM_BOOL: {
                if (pos + 1u > len) return false;
                const uint8_t klen = data[pos++];
                if (klen == 0u || klen >= sizeof(m.key) || pos + klen + 1u > len) return false;
                memcpy(m.key, data + pos, klen);
                m.key[klen] = '\0';
                pos += klen;
                m.boolVal = (data[pos++] != 0u);
                m.kind = VAL_BOOL;
                m.isBinarySensor = true;
                break;
            }
            default:
                return false;
        }
        ++out.count;
    }

    return out.count == expectedCount;
}

namespace detail {

struct BufWriter {
    char* dst;
    size_t cap;
    size_t pos;
    bool overflow;

    BufWriter(char* d, size_t c) : dst(d), cap(c), pos(0), overflow(false) {
        if (dst && cap > 0) {
            dst[0] = '\0';
        }
    }

    void putChar(char ch) {
        if (!dst || cap == 0) {
            overflow = true;
            return;
        }
        if (pos + 1u >= cap) {
            overflow = true;
            return;
        }
        dst[pos++] = ch;
        dst[pos] = '\0';
    }

    void putStr(const char* s) {
        if (!s) return;
        for (const char* p = s; *p != '\0'; ++p) {
            putChar(*p);
        }
    }

    void putJsonStr(const char* s) {
        putChar('"');
        if (s) {
            for (const char* p = s; *p != '\0'; ++p) {
                const unsigned char c = static_cast<unsigned char>(*p);
                if (c == '"' || c == '\\') {
                    putChar('\\');
                    putChar(static_cast<char>(c));
                } else if (c >= 0x20u) {
                    putChar(static_cast<char>(c));
                }
            }
        }
        putChar('"');
    }

    void putInfluxTagVal(const char* s) {
        if (!s || !s[0]) {
            putStr("unnamed");
            return;
        }
        for (const char* p = s; *p != '\0'; ++p) {
            if (*p == ' ' || *p == ',' || *p == '=') {
                putChar('\\');
            }
            putChar(*p);
        }
    }

    void putInt(long v) {
        char tmp[24];
        snprintf(tmp, sizeof(tmp), "%ld", v);
        putStr(tmp);
    }

    void putUInt(unsigned long v) {
        char tmp[24];
        snprintf(tmp, sizeof(tmp), "%lu", v);
        putStr(tmp);
    }

    void putFloat(float v) {
        char tmp[24];
        snprintf(tmp, sizeof(tmp), "%.2f", static_cast<double>(v));
        putStr(tmp);
    }

    void putHex(const uint8_t* data, size_t len) {
        static const char HEX_DIGITS[] = "0123456789ABCDEF";
        for (size_t i = 0; i < len; ++i) {
            putChar(HEX_DIGITS[(data[i] >> 4) & 0x0Fu]);
            putChar(HEX_DIGITS[data[i] & 0x0Fu]);
        }
    }

    size_t finish() const {
        return overflow ? 0u : pos;
    }
};

}  // namespace detail

/**
 * Formats a single UplinkPacket into a JSON object ready for MQTT, Home Assistant,
 * Supabase/PostgREST, Firebase, Node-RED, or custom REST APIs.
 * Returns written byte length (excluding null terminator), or 0 if buffer is too small.
 */
inline size_t formatJson(char* out, size_t cap, const UplinkPacket& pkt) {
    detail::BufWriter w(out, cap);
    char fallbackName[20];
    const char* name = pkt.nodeName;
    if (!name[0]) {
        snprintf(fallbackName, sizeof(fallbackName), "node_%u", static_cast<unsigned>(pkt.nodeId));
        name = fallbackName;
    }

    w.putStr("{\"node_id\":");
    w.putUInt(pkt.nodeId);
    w.putStr(",\"node\":");
    w.putJsonStr(name);
    w.putStr(",\"rssi\":");
    w.putInt(pkt.rssi);
    w.putStr(",\"seq\":");
    w.putUInt(pkt.seq);
    w.putStr(",\"sleepy\":");
    w.putStr(pkt.isSleepy ? "true" : "false");

    TelemetryView tv;
    if (parseTelemetry(pkt.payload, pkt.payloadLen, tv)) {
        w.putStr(",\"metrics\":{");
        for (size_t i = 0; i < tv.count; ++i) {
            if (i > 0) w.putChar(',');
            w.putJsonStr(tv.metrics[i].key);
            w.putChar(':');
            if (tv.metrics[i].kind == VAL_FLOAT) {
                w.putFloat(tv.metrics[i].floatVal);
            } else if (tv.metrics[i].kind == VAL_INT) {
                w.putInt(tv.metrics[i].intVal);
            } else {
                w.putStr(tv.metrics[i].boolVal ? "\"ON\"" : "\"OFF\"");
            }
        }
        w.putChar('}');
    } else {
        w.putStr(",\"raw_hex\":\"");
        w.putHex(pkt.payload, pkt.payloadLen);
        w.putChar('"');
    }

    w.putChar('}');
    return w.finish();
}

/**
 * Drains up to `maxItems` UplinkPackets from an Engine/Network into a single JSON
 * array `[...]` for efficient batched HTTP POST database uploads.
 * Only pops packets that completely fit inside `out[cap]` (never truncates mid-object).
 * Returns byte length written (0 if queue was empty or first item didn't fit).
 */
template <typename UplinkSource>
inline size_t formatJsonBatch(char* out,
                              size_t cap,
                              UplinkSource& net,
                              size_t maxItems = 10,
                              size_t* outCount = nullptr) {
    if (outCount) *outCount = 0;
    if (!out || cap < 3u || maxItems == 0u) {
        return 0u;
    }

    size_t pos = 0;
    out[pos++] = '[';
    out[pos] = '\0';

    size_t count = 0;
    UplinkPacket pkt;

    while (count < maxItems && net.peekUplink(pkt)) {
        const size_t prefixLen = (count > 0u) ? 1u : 0u;
        // Reserve 1 byte for closing ']' + 1 byte for '\0'
        if (pos + prefixLen + 2u >= cap) {
            break;
        }
        const size_t avail = cap - pos - prefixLen - 1u;
        const size_t itemLen = formatJson(out + pos + prefixLen, avail, pkt);
        if (itemLen == 0u) {
            break;
        }
        if (prefixLen > 0u) {
            out[pos] = ',';
        }
        pos += prefixLen + itemLen;
        net.dropUplink();
        ++count;
    }

    if (count == 0u) {
        out[0] = '\0';
        return 0u;
    }

    out[pos++] = ']';
    out[pos] = '\0';
    if (outCount) *outCount = count;
    return pos;
}

/**
 * Formats an UplinkPacket into InfluxDB v1/v2 Line Protocol:
 *   <measurement>,node=<name>,node_id=<id> rssi=<rssi>i,<metric>=<val>,...
 */
inline size_t formatInfluxLine(char* out,
                               size_t cap,
                               const char* measurement,
                               const UplinkPacket& pkt) {
    detail::BufWriter w(out, cap);
    w.putInfluxTagVal((measurement && measurement[0]) ? measurement : "apn_sensors");
    w.putStr(",node=");
    w.putInfluxTagVal(pkt.nodeName);
    w.putStr(",node_id=");
    w.putUInt(pkt.nodeId);
    w.putStr(" rssi=");
    w.putInt(pkt.rssi);
    w.putChar('i');

    TelemetryView tv;
    if (parseTelemetry(pkt.payload, pkt.payloadLen, tv)) {
        for (size_t i = 0; i < tv.count; ++i) {
            w.putChar(',');
            w.putInfluxTagVal(tv.metrics[i].key);
            w.putChar('=');
            if (tv.metrics[i].kind == VAL_FLOAT) {
                w.putFloat(tv.metrics[i].floatVal);
            } else if (tv.metrics[i].kind == VAL_INT) {
                w.putInt(tv.metrics[i].intVal);
                w.putChar('i');
            } else {
                w.putStr(tv.metrics[i].boolVal ? "true" : "false");
            }
        }
    } else {
        w.putStr(",raw_hex=\"");
        w.putHex(pkt.payload, pkt.payloadLen);
        w.putChar('"');
    }
    return w.finish();
}

namespace ha {

inline size_t buildStateTopic(char* out,
                              size_t cap,
                              const char* basePrefix,
                              uint16_t nodeId) {
    detail::BufWriter w(out, cap);
    w.putStr((basePrefix && basePrefix[0]) ? basePrefix : "apn");
    w.putStr("/node_");
    w.putUInt(nodeId);
    w.putStr("/state");
    return w.finish();
}

inline size_t buildCommandTopic(char* out,
                                size_t cap,
                                const char* basePrefix,
                                uint16_t nodeId,
                                const char* switchKey) {
    detail::BufWriter w(out, cap);
    w.putStr((basePrefix && basePrefix[0]) ? basePrefix : "apn");
    w.putStr("/node_");
    w.putUInt(nodeId);
    w.putChar('/');
    w.putStr((switchKey && switchKey[0]) ? switchKey : "cmd");
    w.putStr("/set");
    return w.finish();
}

inline size_t buildDiscoveryTopic(char* out,
                                  size_t cap,
                                  const char* discoveryPrefix,
                                  const DecodedMetric& metric,
                                  uint16_t nodeId) {
    detail::BufWriter w(out, cap);
    w.putStr((discoveryPrefix && discoveryPrefix[0]) ? discoveryPrefix : "homeassistant");
    w.putChar('/');
    w.putStr(metric.isBinarySensor ? "binary_sensor" : "sensor");
    w.putStr("/apn_");
    w.putUInt(nodeId);
    w.putChar('_');
    w.putStr(metric.key);
    w.putStr("/config");
    return w.finish();
}

/**
 * Builds a Home Assistant MQTT Auto-Discovery JSON payload for a sensor or
 * binary_sensor entity decoded from `apn::Telemetry`.
 */
inline size_t buildSensorDiscoveryJson(char* out,
                                       size_t cap,
                                       const char* basePrefix,
                                       uint16_t nodeId,
                                       const char* nodeName,
                                       const DecodedMetric& metric) {
    detail::BufWriter w(out, cap);
    const MetricMeta meta = getStandardMetricMeta(metric.type);
    const bool isCustom = (metric.type == METRIC_CUSTOM_FLOAT ||
                           metric.type == METRIC_CUSTOM_INT ||
                           metric.type == METRIC_CUSTOM_BOOL);

    char devName[24];
    if (nodeName && nodeName[0]) {
        strncpy(devName, nodeName, sizeof(devName) - 1);
        devName[sizeof(devName) - 1] = '\0';
    } else {
        snprintf(devName, sizeof(devName), "APN Node %u", static_cast<unsigned>(nodeId));
    }

    char stateTopic[64];
    buildStateTopic(stateTopic, sizeof(stateTopic), basePrefix, nodeId);

    char uniqId[48];
    snprintf(uniqId, sizeof(uniqId), "apn_%u_%s", static_cast<unsigned>(nodeId), metric.key);

    w.putStr("{\"name\":");
    w.putJsonStr(isCustom ? metric.key : meta.friendlyName);
    w.putStr(",\"uniq_id\":");
    w.putJsonStr(uniqId);
    w.putStr(",\"stat_t\":");
    w.putJsonStr(stateTopic);
    w.putStr(",\"val_tpl\":\"{{ value_json.metrics.");
    w.putStr(metric.key);
    w.putStr(" }}\"");

    if (!isCustom) {
        if (meta.haDeviceClass[0]) {
            w.putStr(",\"dev_cla\":");
            w.putJsonStr(meta.haDeviceClass);
        }
        if (meta.unit[0]) {
            w.putStr(",\"unit_of_meas\":");
            w.putJsonStr(meta.unit);
        }
        if (meta.haStateClass[0]) {
            w.putStr(",\"stat_cla\":");
            w.putJsonStr(meta.haStateClass);
        }
    }

    if (metric.isBinarySensor) {
        w.putStr(",\"pl_on\":\"ON\",\"pl_off\":\"OFF\"");
    }

    w.putStr(",\"dev\":{\"ids\":[\"apn_");
    w.putUInt(nodeId);
    w.putStr("\"],\"name\":");
    w.putJsonStr(devName);
    w.putStr(",\"mf\":\"AutoPairingNetwork\",\"mdl\":\"APN Node\"}}");
    return w.finish();
}

/**
 * Builds a Home Assistant MQTT Auto-Discovery JSON payload (and optionally the
 * discovery config topic) for a remote-controllable Switch (e.g., OLED ON/OFF).
 */
inline size_t buildSwitchDiscoveryJson(char* out,
                                       size_t cap,
                                       const char* discoveryPrefix,
                                       const char* basePrefix,
                                       uint16_t nodeId,
                                       const char* nodeName,
                                       const char* switchKey,
                                       const char* friendlyName,
                                       char* outConfigTopic = nullptr,
                                       size_t topicCap = 0) {
    const char* key = (switchKey && switchKey[0]) ? switchKey : "oled";
    if (outConfigTopic && topicCap > 0) {
        detail::BufWriter tw(outConfigTopic, topicCap);
        tw.putStr((discoveryPrefix && discoveryPrefix[0]) ? discoveryPrefix : "homeassistant");
        tw.putStr("/switch/apn_");
        tw.putUInt(nodeId);
        tw.putChar('_');
        tw.putStr(key);
        tw.putStr("/config");
    }

    char cmdTopic[64];
    buildCommandTopic(cmdTopic, sizeof(cmdTopic), basePrefix, nodeId, key);

    char devName[24];
    if (nodeName && nodeName[0]) {
        strncpy(devName, nodeName, sizeof(devName) - 1);
        devName[sizeof(devName) - 1] = '\0';
    } else {
        snprintf(devName, sizeof(devName), "APN Node %u", static_cast<unsigned>(nodeId));
    }

    char uniqId[48];
    snprintf(uniqId, sizeof(uniqId), "apn_%u_%s_sw", static_cast<unsigned>(nodeId), key);

    detail::BufWriter w(out, cap);
    w.putStr("{\"name\":");
    w.putJsonStr((friendlyName && friendlyName[0]) ? friendlyName : key);
    w.putStr(",\"uniq_id\":");
    w.putJsonStr(uniqId);
    w.putStr(",\"cmd_t\":");
    w.putJsonStr(cmdTopic);
    w.putStr(",\"pl_on\":\"ON\",\"pl_off\":\"OFF\",\"opt\":true");
    w.putStr(",\"dev\":{\"ids\":[\"apn_");
    w.putUInt(nodeId);
    w.putStr("\"],\"name\":");
    w.putJsonStr(devName);
    w.putStr(",\"mf\":\"AutoPairingNetwork\",\"mdl\":\"APN Node\"}}");
    return w.finish();
}

}  // namespace ha

}  // namespace apn
