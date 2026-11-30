/**
 * 00_Easy_OledOrRelayNode.ino
 *
 * The easiest possible remote-controlled OLED / LED / Relay node!
 * From the Hub (or another node), just call:
 *   net.turnOn("oled");
 *   net.turnOff("oled");
 *   net.toggle("oled");
 *   net.sendDisplayText("oled", "Temp: 22.8 C");
 */

#include <AutoPairingNetwork.h>

AutoPairingNetwork net;

void setup() {
    Serial.begin(115200);

    // 1. Automatically drive a GPIO pin (relay or built-in LED) on turnOn/turnOff/toggle
#ifdef LED_BUILTIN
    net.bindPin(LED_BUILTIN);
#endif

    // 2. React to remote ON/OFF switches (e.g. OLED display power)
    net.onSwitch([](bool on) {
        Serial.println(on ? F("[OLED] ON") : F("[OLED] OFF"));
        // display.ssd1306_command(on ? SSD1306_DISPLAYON : SSD1306_DISPLAYOFF);
    });

    // 3. React to remote text messages (guaranteed null-terminated C-string)
    net.onText([](const char* text) {
        Serial.print(F("[OLED TEXT] "));
        Serial.println(text);
    });

    // Optional: also turn a local button (GPIO 0) into a remote toggle for another node!
    // net.bindButtonToggle(0, "livingroom-lamp");

    net.startNode("oled");
}

void loop() {
    net.update();
}
