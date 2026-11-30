/**
 * Mock-SDK compilation test for AutoPairingNetwork platform headers and public API.
 * Tests ESP32 (IDF 4.4, 5.1, 5.5), ESP8266, and Arduino WiFi UDP under C++11 & C++17.
 */
#include <cstdint>
#include <cstring>
#include <cstddef>

// ---------------- Mock Arduino Core ----------------
#ifndef ARDUINO
#define ARDUINO 10819
#endif

#define F(x) x
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define LED_BUILTIN 13
#define HEX 16

static uint32_t g_mockMillis = 0;
inline uint32_t millis() { return g_mockMillis++; }
inline void delay(uint32_t ms) { g_mockMillis += ms; }
inline void yield() {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return HIGH; }

struct IPAddress {
    uint8_t bytes[4];
    IPAddress() { bytes[0] = bytes[1] = bytes[2] = bytes[3] = 0; }
    IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
        bytes[0] = a; bytes[1] = b; bytes[2] = c; bytes[3] = d;
    }
    uint8_t operator[](int i) const { return bytes[i]; }
};

struct MockSerial {
    void begin(unsigned long) {}
    bool available() { return false; }
    template <typename T> void print(const T&) {}
    template <typename T> void print(const T&, int) {}
    template <typename T> void println(const T&) {}
    void println() {}
};
static MockSerial Serial;

struct MockEEPROM {
    void begin(int) {}
    template <typename T> void get(int, T&) {}
    template <typename T> void put(int, const T&) {}
    bool commit() { return true; }
    void end() {}
};
static MockEEPROM EEPROM;

struct WiFiUDP {
    uint8_t begin(uint16_t) { return 1; }
    void stop() {}
    int beginPacket(IPAddress, uint16_t) { return 1; }
    size_t write(const uint8_t*, size_t n) { return n; }
    int endPacket() { return 1; }
    int parsePacket() { return 0; }
    int read(uint8_t*, int) { return 0; }
    void flush() {}
    IPAddress remoteIP() { return IPAddress(); }
    uint16_t remotePort() { return 4210; }
};

struct WiFiClient {};
struct WiFiClientSecure : WiFiClient {
    void setInsecure() {}
};
struct HTTPClient {
    bool begin(WiFiClient&, const char*) { return true; }
    void addHeader(const char*, const char*) {}
    int POST(uint8_t*, size_t) { return 200; }
    void end() {}
};
struct MockMqttClient {
    void setBufferSize(uint16_t) {}
    void setCallback(void (*)(char*, uint8_t*, unsigned int)) {}
    bool connected() { return true; }
    bool connect(const char*) { return true; }
    bool connect(const char*, const char*, const char*) { return true; }
    bool subscribe(const char*) { return true; }
    void loop() {}
    bool publish(const char*, const char*, bool = false) { return true; }
};

#if defined(MOCK_ESP32)
#define ARDUINO_ARCH_ESP32 1
#define RTC_DATA_ATTR
#define ESP_OK 0
#define ESP_NOW_SEND_SUCCESS 0
#define WIFI_OFF 0
#define WIFI_STA 1
#define WIFI_AP 2
#define WIFI_AP_STA 3
#define WIFI_MODE_NULL 0
#define WIFI_IF_STA 0
#define WIFI_SECOND_CHAN_NONE 0
#define WIFI_PS_NONE 0
#define WL_CONNECTED 3
#define pdPASS 1
#define pdFAIL 0
#define portMAX_DELAY 0xFFFFFFFFu
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_IDF_VERSION_VAL(a, b, c) (((a) << 16) | ((b) << 8) | (c))
#ifndef MOCK_IDF_VER
#define MOCK_IDF_VER ESP_IDF_VERSION_VAL(5, 5, 0)
#endif
#define ESP_IDF_VERSION MOCK_IDF_VER

typedef int esp_err_t;
typedef int wifi_mode_t;
typedef int wifi_ps_type_t;
typedef int esp_now_send_status_t;
typedef int BaseType_t;
typedef void* SemaphoreHandle_t;
typedef void* TaskHandle_t;
typedef void (*TaskFunction_t)(void*);
typedef struct { int rssi; } wifi_pkt_rx_ctrl_t;
typedef struct { uint8_t src_addr[6]; wifi_pkt_rx_ctrl_t* rx_ctrl; } esp_now_recv_info_t;
typedef struct { uint8_t des_addr[6]; } wifi_tx_info_t;
typedef struct {
    uint8_t peer_addr[6];
    uint8_t lmk[16];
    uint8_t channel;
    int ifidx;
    bool encrypt;
} esp_now_peer_info_t;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
typedef void (*esp_now_recv_cb_t)(const esp_now_recv_info_t*, const uint8_t*, int);
#else
typedef void (*esp_now_recv_cb_t)(const uint8_t*, const uint8_t*, int);
#endif
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
typedef void (*esp_now_send_cb_t)(const wifi_tx_info_t*, esp_now_send_status_t);
#else
typedef void (*esp_now_send_cb_t)(const uint8_t*, esp_now_send_status_t);
#endif

struct MockWiFi {
    void persistent(bool) {}
    void setAutoReconnect(bool) {}
    void begin(const char*, const char*) {}
    void disconnect(bool = false) {}
    wifi_mode_t getMode() { return WIFI_OFF; }
    void mode(wifi_mode_t) {}
    int status() { return 0; }
    int channel() { return 1; }
    IPAddress localIP() { return IPAddress(192, 168, 1, 10); }
    IPAddress subnetMask() { return IPAddress(255, 255, 255, 0); }
};
static MockWiFi WiFi;

struct Preferences {
    bool begin(const char*, bool) { return true; }
    void end() {}
    size_t getBytesLength(const char*) { return 0; }
    size_t getBytes(const char*, void*, size_t) { return 0; }
    size_t putBytes(const char*, const void*, size_t l) { return l; }
    void remove(const char*) {}
};

inline esp_err_t esp_wifi_get_mac(int, uint8_t mac[6]) { std::memset(mac, 0xAA, 6); return ESP_OK; }
inline esp_err_t esp_wifi_set_ps(wifi_ps_type_t) { return ESP_OK; }
inline esp_err_t esp_now_init() { return ESP_OK; }
inline esp_err_t esp_now_deinit() { return ESP_OK; }
inline esp_err_t esp_now_set_pmk(const uint8_t*) { return ESP_OK; }
inline esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t) { return ESP_OK; }
inline esp_err_t esp_now_register_send_cb(esp_now_send_cb_t) { return ESP_OK; }
inline esp_err_t esp_now_unregister_recv_cb() { return ESP_OK; }
inline esp_err_t esp_now_unregister_send_cb() { return ESP_OK; }
inline esp_err_t esp_wifi_set_promiscuous(bool) { return ESP_OK; }
inline esp_err_t esp_wifi_set_channel(uint8_t, int) { return ESP_OK; }
inline bool esp_now_is_peer_exist(const uint8_t*) { return false; }
inline esp_err_t esp_now_add_peer(const esp_now_peer_info_t*) { return ESP_OK; }
inline esp_err_t esp_now_mod_peer(const esp_now_peer_info_t*) { return ESP_OK; }
inline esp_err_t esp_now_del_peer(const uint8_t*) { return ESP_OK; }
inline esp_err_t esp_now_send(const uint8_t*, const uint8_t*, size_t) { return ESP_OK; }
inline void esp_sleep_enable_timer_wakeup(uint64_t) {}
inline void esp_deep_sleep_start() {}
inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex() { return reinterpret_cast<SemaphoreHandle_t>(1); }
inline void vSemaphoreDelete(SemaphoreHandle_t) {}
inline BaseType_t xSemaphoreTakeRecursive(SemaphoreHandle_t, uint32_t) { return pdPASS; }
inline BaseType_t xSemaphoreGiveRecursive(SemaphoreHandle_t) { return pdPASS; }
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t, const char*, uint32_t, void*, int, TaskHandle_t*, int) { return pdPASS; }
inline BaseType_t xTaskCreate(TaskFunction_t, const char*, uint32_t, void*, int, TaskHandle_t*) { return pdPASS; }
inline void vTaskDelay(uint32_t) {}
inline void vTaskDelete(TaskHandle_t) {}

#elif defined(MOCK_ESP8266)
#define ARDUINO_ARCH_ESP8266 1
#define WIFI_OFF 0
#define WIFI_STA 1
#define WIFI_AP 2
#define WIFI_AP_STA 3
#define WL_CONNECTED 3
#define STATION_IF 0
#define ESP_NOW_ROLE_COMBO 3
#define NONE_SLEEP_T 0

typedef int WiFiMode_t;
typedef void (*esp_now_recv_cb_t)(uint8_t*, uint8_t*, uint8_t);
typedef void (*esp_now_send_cb_t)(uint8_t*, uint8_t);

struct MockWiFi8266 {
    void persistent(bool) {}
    void setAutoReconnect(bool) {}
    void begin(const char*, const char*) {}
    WiFiMode_t getMode() { return WIFI_OFF; }
    void mode(WiFiMode_t) {}
    void disconnect(bool = false) {}
    int status() { return 0; }
    int channel() { return 1; }
    IPAddress localIP() { return IPAddress(192, 168, 1, 20); }
    IPAddress subnetMask() { return IPAddress(255, 255, 255, 0); }
};
static MockWiFi8266 WiFi;

struct MockESP {
    bool rtcUserMemoryRead(uint32_t, uint32_t*, size_t) { return false; }
    bool rtcUserMemoryWrite(uint32_t, uint32_t*, size_t) { return true; }
    void deepSleep(uint64_t) {}
};
static MockESP ESP;

inline void wifi_get_macaddr(int, uint8_t mac[6]) { std::memset(mac, 0xBB, 6); }
inline bool wifi_set_channel(uint8_t) { return true; }
inline bool wifi_set_sleep_type(int) { return true; }
inline int esp_now_init() { return 0; }
inline int esp_now_deinit() { return 0; }
inline int esp_now_set_self_role(uint8_t) { return 0; }
inline int esp_now_set_kok(uint8_t*, uint8_t) { return 0; }
inline int esp_now_register_recv_cb(esp_now_recv_cb_t) { return 0; }
inline int esp_now_register_send_cb(esp_now_send_cb_t) { return 0; }
inline int esp_now_is_peer_exist(uint8_t*) { return 0; }
inline int esp_now_add_peer(uint8_t*, uint8_t, uint8_t, uint8_t*, uint8_t) { return 0; }
inline int esp_now_set_peer_channel(uint8_t*, uint8_t) { return 0; }
inline int esp_now_del_peer(uint8_t*) { return 0; }
inline int esp_now_send(uint8_t*, uint8_t*, int) { return 0; }

#elif defined(MOCK_UDP)
#define WL_CONNECTED 3
#define APN_INTERNAL_HAS_WIFI 1
#define APN_INTERNAL_HAS_UDP 1
#define APN_WIFI_HEADER <WiFi.h>
#define APN_UDP_HEADER <WiFiUdp.h>

struct MockWiFiUdp {
    void begin(const char*, const char*) {}
    int status() { return 3; }
    IPAddress localIP() { return IPAddress(192, 168, 1, 50); }
    IPAddress subnetMask() { return IPAddress(255, 255, 255, 0); }
};
static MockWiFiUdp WiFi;
#endif

// Prevent TransportEsp32 / TransportEsp8266 from re-including real SDK headers by defining include guards
#if defined(MOCK_ESP32)
#define _ARDUINO_H_
#define _WIFIS3_H_
#define Arduino_h
#define WiFi_h
#define __ESP_NOW_H__
#define __ESP_WIFI_H__
#define __ESP_SLEEP_H__
#define _PREFERENCES_H_
#define __ESP_IDF_VERSION_H__
#elif defined(MOCK_ESP8266)
#define Arduino_h
#define WiFi_h
#define __ESP8266WIFI_H__
#define __ESPNOW_H__
#define EEPROM_h
#define __USER_INTERFACE_H__
#endif

#include "AutoPairingNetwork.h"

int main() {
    Serial.begin(115200);
    (void)EEPROM;
    AutoPairingNetwork net;
    net.onData([](const apn::PacketInfo& info, const uint8_t* data, size_t len) {
        (void)info;
        (void)data;
        (void)len;
    });
    net.onCommand([](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        (void)info;
        (void)cmdId;
        (void)payload;
        (void)len;
    });
    net.connectWiFi("ssid", "pass", 100);
    net.beginGatewayHub("test-net", "gw-hub");
    net.sendToWebhook("https://example.com/hook", "tok");
    net.sendToInfluxDB("http://127.0.0.1:8086/api/v2/write", "tok");
    net.sendToHomeAssistantWebhook("http://127.0.0.1:8123/api/webhook/abc");
    net.bindPin(LED_BUILTIN);
    net.bindButtonToggle(0, "oled");
    net.onSwitch([](bool) {});
    net.onText([](const char*) {});
    net.onValue([](float) {});
    net.onJson([](const char*) {});
    net.onMetric([](const char*, const char*, float) {});
    net.update();
    net.reading().temperature(21.5f).humidity(50.0f).send();
    net.turnOn("oled");
    net.toggle("oled");
    net.sendDisplayText("oled", "hi");
    net.setSleepSeconds("bedroom", 120);
    (void)net.everySeconds(5);

    MockMqttClient mqtt;
    apn::HomeAssistantMqtt ha(net);
    ha.begin(mqtt, "gw", "u", "p");
    ha.update(mqtt);

    apn::UplinkPacket pkt;
    net.popUplink(pkt);
    uint8_t val = 1;
    net.sendCommand("oled-panel", 1, val);
    net.end();
    return 0;
}
