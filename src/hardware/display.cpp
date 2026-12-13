#include "hardware/display.h"

#include "config.h"
#include <Adafruit_SSD1306.h>
#include <Wire.h>

namespace {
constexpr uint8_t kWidthPixels = 128;
constexpr uint8_t kHeightPixels = 64;
constexpr uint8_t kTextSize = 2;
constexpr int16_t kTextTopPixels = 10;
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
    display.setTextSize(kTextSize);
    display.setTextColor(WHITE);
    display.setCursor(0, kTextTopPixels);
    display.println(output);
    display.display();
}
