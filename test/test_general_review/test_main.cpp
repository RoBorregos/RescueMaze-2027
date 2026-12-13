#include <Arduino.h>
#include <Wire.h>
#include <unity.h>

#include "hardware/BNO.h"
#include "Pins_ID.h"
#include "hardware/TCS.h"
#include "hardware/VLX.h"
#include "config.h"

namespace {
constexpr uint8_t kVlxModelIdRegister = 0xC0;
constexpr uint8_t kVlxModelId = 0xEE;

struct I2cBus {
  TwoWire *wire;
  const char *name;
  uint8_t sda;
  uint8_t scl;
};

struct BusScanResult {
  uint8_t addresses[112]{};
  uint8_t deviceCount = 0;
  bool sdaHigh = false;
  bool sclHigh = false;
};

struct GpioPinConfiguration {
  uint32_t mux;
  bool output;
};

I2cBus buses[] = {
    {&Wire, "Wire", Pins::i2cSda, Pins::i2cScl},
    {&Wire1, "Wire1", Pins::i2c1Sda, Pins::i2c1Scl},
    {&Wire2, "Wire2", 25, 24},
};

VLX rangeSensors[VLX::kSlotCount];
BusScanResult busResults[sizeof(buses) / sizeof(buses[0])];
bool bnoPassed = false;
bool tcsPassed = false;
bool vlxPassed = false;

bool responds(TwoWire &wire, uint8_t address) {
  wire.beginTransmission(address);
  return wire.endTransmission() == 0;
}

GpioPinConfiguration selectGpioInput(uint8_t pin) {
  constexpr uint32_t kGpioInputMux = 5 | 0x10;
  const uint32_t pinMask = digitalPinToBitMask(pin);
  const GpioPinConfiguration previous{
      *portConfigRegister(pin), (*portModeRegister(pin) & pinMask) != 0};
  *portModeRegister(pin) &= ~pinMask;
  *portConfigRegister(pin) = kGpioInputMux;
  return previous;
}

void restorePinConfiguration(uint8_t pin, const GpioPinConfiguration &configuration) {
  const uint32_t pinMask = digitalPinToBitMask(pin);
  if (configuration.output) *portModeRegister(pin) |= pinMask;
  else *portModeRegister(pin) &= ~pinMask;
  *portConfigRegister(pin) = configuration.mux;
}

void readBusLineLevels(const I2cBus &bus, bool &sdaHigh, bool &sclHigh) {
  const GpioPinConfiguration previousSda = selectGpioInput(bus.sda);
  const GpioPinConfiguration previousScl = selectGpioInput(bus.scl);
  delayMicroseconds(10);
  sdaHigh = digitalRead(bus.sda) == HIGH;
  sclHigh = digitalRead(bus.scl) == HIGH;
  restorePinConfiguration(bus.sda, previousSda);
  restorePinConfiguration(bus.scl, previousScl);
}

bool readRegister(TwoWire &wire, uint8_t address, uint8_t reg, uint8_t &value) {
  wire.beginTransmission(address);
  wire.write(reg);
  if (wire.endTransmission(false) != 0 || wire.requestFrom(address, uint8_t{1}) != 1) {
    return false;
  }
  value = wire.read();
  return true;
}

void printAddress(uint8_t address) {
  Serial.printf("0x%02X", unsigned(address));
}

void scanBuses() {
  for (size_t index = 0; index < sizeof(buses) / sizeof(buses[0]); ++index) {
    I2cBus &bus = buses[index];
    BusScanResult &result = busResults[index];
    readBusLineLevels(bus, result.sdaHigh, result.sclHigh);
    Serial.printf("%s (SDA %u=%s, SCL %u=%s):\n", bus.name, unsigned(bus.sda),
                  result.sdaHigh ? "HIGH" : "LOW", unsigned(bus.scl),
                  result.sclHigh ? "HIGH" : "LOW");
    if (!result.sdaHigh || !result.sclHigh) {
      Serial.printf("  ERROR: %s channel has a LOW I2C line; scan skipped\n", bus.name);
      continue;
    }

    for (uint8_t address = 0x08; address <= 0x77; ++address) {
      if (!responds(*bus.wire, address)) continue;
      result.addresses[result.deviceCount++] = address;
      printAddress(address);
      Serial.println();
    }
    if (result.deviceCount == 0) Serial.println("  no devices found");
  }
}

void checkBusScan() {
  for (const BusScanResult &result : busResults) {
    TEST_ASSERT_TRUE_MESSAGE(result.sdaHigh && result.sclHigh,
                             "An I2C bus line is LOW");
  }
}

void checkBno() {
  bool found = false;
  Serial.print("BNO08x on Wire1:");
  for (uint8_t address : BnoConfig::kAddresses) {
    if (!responds(Wire1, address)) continue;
    Serial.print(' ');
    printAddress(address);
    found = true;
  }
  if (!found) Serial.print(" not detected at 0x4A or 0x4B");
  Serial.println();

  BNO sensor;
  sensor.setupBNO();
  float headingDegrees = 0.0f;
  const bool ready = sensor.tryReadHeading(headingDegrees);
  Serial.printf("BNO report: %s\n", ready ? "available" : "unavailable");
  bnoPassed = ready;
  TEST_ASSERT_TRUE_MESSAGE(bnoPassed, "BNO08x did not provide a valid heading on Wire1");
}

void checkTcs() {
  TCS sensor;
  const bool ready = sensor.init();
  Serial.printf("TCS34725 on Wire1 at 0x29: %s\n", ready ? "detected" : "not detected");
  if (!ready) {
    tcsPassed = false;
    TEST_FAIL_MESSAGE("TCS34725 was not detected on Wire1 at 0x29");
  }

  const bool validSample = sensor.updateRGBC();
  Serial.printf("TCS RGBC reading: %s\n", validSample ? "valid" : "unavailable");
  tcsPassed = validSample;
  TEST_ASSERT_TRUE_MESSAGE(tcsPassed, "TCS did not return a usable RGBC sample");
}

void checkVlx() {
  const bool allSensorsInitialized = VLX::beginInstalled(rangeSensors);
  uint8_t detected = 0;
  uint8_t configured = 0;

  for (uint8_t slot = 0; slot < VLX::kSlotCount; ++slot) {
    const uint8_t connector = vlxID::connectors[slot];
    if (connector == vlxID::kNone) continue;
    ++configured;

    const uint8_t address = connector == Pins::vlxWithoutXshut
                                ? 0x29
                                : static_cast<uint8_t>(0x30 + connector - 1);
    uint8_t model = 0;
    const bool respondsAtAddress = responds(Wire, address);
    const bool modelRead = readRegister(Wire, address, kVlxModelIdRegister, model);
    const bool present = rangeSensors[slot].initialized && modelRead && model == kVlxModelId;
    Serial.printf("VLX%u on Wire at ", unsigned(connector));
    printAddress(address);
    Serial.printf(": %s\n", present ? "detected" : "not detected");
    if (!present) {
      Serial.printf("  initialized=%s, address response=%s, model ID=",
                    rangeSensors[slot].initialized ? "yes" : "no",                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        
                    respondsAtAddress ? "yes" : "no");
      if (modelRead) Serial.printf("0x%02X\n", unsigned(model));
      else Serial.println("unavailable");
      if (connector == Pins::vlxWithoutXshut) {
        Serial.printf("  temporary address 0x38 response=%s\n",
                      responds(Wire, 0x38) ? "yes" : "no");
      }
    }
    if (present) ++detected;
  }

  Serial.printf("VLX summary: %u of %u configured sensor(s) detected\n",
                unsigned(detected), unsigned(configured));
  vlxPassed = allSensorsInitialized && configured == detected;
  TEST_ASSERT_TRUE_MESSAGE(vlxPassed, "One or more configured VLX sensors failed");
}

void printSummary() {
  uint16_t totalDevices = 0;
  uint8_t busErrors = 0;
  Serial.println("=== I2C and sensor summary ===");
  for (size_t index = 0; index < sizeof(buses) / sizeof(buses[0]); ++index) {
    const I2cBus &bus = buses[index];
    const BusScanResult &result = busResults[index];
    const bool busReady = result.sdaHigh && result.sclHigh;
    Serial.printf("%s: %s, %u device(s)", bus.name, busReady ? "OK" : "ERROR",
                  unsigned(result.deviceCount));
    if (!busReady) {
      Serial.printf(" (SDA=%s, SCL=%s)", result.sdaHigh ? "HIGH" : "LOW",
                    result.sclHigh ? "HIGH" : "LOW");
      ++busErrors;
    }
    if (result.deviceCount > 0) {
      Serial.print(" at");
      for (uint8_t addressIndex = 0; addressIndex < result.deviceCount; ++addressIndex) {
        Serial.print(' ');
        printAddress(result.addresses[addressIndex]);
      }
    }
    Serial.println();
    totalDevices += result.deviceCount;
  }
  Serial.printf("Total I2C devices: %u\n", unsigned(totalDevices));
  Serial.printf("Sensor checks: BNO=%s, TCS=%s, VLX=%s\n",
                bnoPassed ? "OK" : "ERROR", tcsPassed ? "OK" : "ERROR",
                vlxPassed ? "OK" : "ERROR");
  Serial.printf("I2C channel errors: %u\n", unsigned(busErrors));
}
} // namespace

void setup() {
  Serial.begin(Comms::kUsbBaudRate);
  delay(2000);

  Wire.begin();
  Wire1.begin();
  Wire2.setSDA(25);
  Wire2.setSCL(24);
  Wire2.begin();
  Wire.setClock(Comms::kI2cClockHz);
  Wire1.setClock(Comms::kI2cClockHz);
  Wire2.setClock(Comms::kI2cClockHz);

  scanBuses();
  UNITY_BEGIN();
  RUN_TEST(checkBusScan);
  RUN_TEST(checkBno);
  RUN_TEST(checkTcs);
  RUN_TEST(checkVlx);
  printSummary();
  UNITY_END();
}

void loop() {}

