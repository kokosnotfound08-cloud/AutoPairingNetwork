/**
 * 03_OledDisplayNode.ino
 *
 * Always-on node ("oled-panel") that listens for remote commands from the Hub
 * or any other node in the network to turn an OLED display ON/OFF, adjust
 * contrast, or show text.
 *
 * Compiles out of the box using Serial + LED_BUILTIN.
 * Uncomment `#define USE_ADAFRUIT_SSD1306` if you have Adafruit_SSD1306 installed.
 */

#include <AutoPairingNetwork.h>

// #define USE_ADAFRUIT_SSD1306
#ifdef USE_ADAFRUIT_SSD1306
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
Adafruit_SSD1306 display(128, 64, &Wire, -1);
#endif

enum AppCommand : uint8_t {
    CMD_OLED_POWER = 1,
    CMD_OLED_TEXT = 2
};

AutoPairingNetwork net;
bool g_oledOn = true;
char g_lastText[64] = "Waiting for data...";

void applyOledState() {
#ifdef LED_BUILTIN
    digitalWrite(LED_BUILTIN, g_oledOn ? HIGH : LOW);
#endif
    Serial.print(F("[OLED] Power="));
    Serial.print(g_oledOn ? F("ON") : F("OFF"));
    Serial.print(F(" Text=\""));
    Serial.print(g_lastText);
    Serial.println(F("\""));

#ifdef USE_ADAFRUIT_SSD1306
    display.ssd1306_command(g_oledOn ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
    if (g_oledOn) {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);
        display.println(g_lastText);
        display.display();
    }
#endif
}

void setup() {
    Serial.begin(115200);
    delay(300);

#ifdef LED_BUILTIN
    pinMode(LED_BUILTIN, OUTPUT);
#endif
#ifdef USE_ADAFRUIT_SSD1306
    display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
#endif

    net.onCommand([](const apn::PacketInfo& info, uint8_t cmdId, const uint8_t* payload, size_t len) {
        Serial.print(F("Remote command "));
        Serial.print(cmdId);
        Serial.print(F(" from node ID="));
        Serial.println(info.srcId);

        if (cmdId == CMD_OLED_POWER && len >= 1) {
            g_oledOn = (payload[0] != 0);
            applyOledState();
        } else if (cmdId == CMD_OLED_TEXT && len > 0) {
            size_t copyLen = (len < sizeof(g_lastText) - 1) ? len : (sizeof(g_lastText) - 1);
            memcpy(g_lastText, payload, copyLen);
            g_lastText[copyLen] = '\0';
            g_oledOn = true;
            applyOledState();
        }
    });

    net.onNodePaired([](uint16_t nodeId, const uint8_t hubMac[6], uint8_t ch) {
        (void)hubMac;
        Serial.print(F("Paired as 'oled-panel' ID="));
        Serial.print(nodeId);
        Serial.print(F(" on channel "));
        Serial.println(ch);
    });

    net.beginNode("home-sensors", "oled-panel");
    applyOledState();
}

void loop() {
    net.update();
}
