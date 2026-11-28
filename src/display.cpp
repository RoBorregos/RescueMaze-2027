#include "display.h"

#include "config.h"
#include <Adafruit_SSD1306.h>
#include <Wire.h>

namespace {
constexpr uint8_t kWidthPixels = 128;
constexpr uint8_t kHeightPixels = 64;
Adafruit_SSD1306 display(kWidthPixels, kHeightPixels, &Wire, -1);
bool ready = false;
}

void Display::begin() {
    ready = false;
    Wire.beginTransmission(Comms::kOledAddress);
    if (Wire.endTransmission() != 0) {
        if (Debug::kDebugDisplay) Serial.println("OLED not detected.");
        return;
    }

    ready = display.begin(SSD1306_SWITCHCAPVCC, Comms::kOledAddress, true, false);
    if (!ready) {
        if (Debug::kDebugDisplay) Serial.println("OLED initialization failed.");
        return;
    }
    if (Debug::kDebugDisplay) Serial.println("OLED ready.");
}

void Display::print(const String &output) {
    if (!ready) {
        return;
    }

    display.clearDisplay();
    display.setTextSize(2);
    display.setTextColor(WHITE);
    display.setCursor(0, 10);
    display.println(output);
    display.display();
}
