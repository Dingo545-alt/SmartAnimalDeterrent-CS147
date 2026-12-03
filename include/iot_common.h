#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include "iot_pins.h"

inline void iotStartSerial(const char* activityName) {
  Serial.begin(115200);
  delay(600);
  Serial.println();
  Serial.println("========================================");
  Serial.println(activityName);
  Serial.println("========================================");
}

inline void iotInitI2C() {
  Wire.begin(IoTPins::I2C_SDA, IoTPins::I2C_SCL);
}

inline void iotInitSPI() {
  SPI.begin(IoTPins::SPI_SCK, IoTPins::SPI_MISO, IoTPins::SPI_MOSI);
}

// True once every intervalMs (non-blocking).
inline bool iotEvery(uint32_t intervalMs, uint32_t& lastMs) {
  const uint32_t now = millis();
  if (now - lastMs >= intervalMs) {
    lastMs = now;
    return true;
  }
  return false;
}

// SCAN command: list I2C devices.
inline void iotI2CScan() {
  Serial.println("Scanning I2C bus...");
  int count = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("  found 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      count++;
    }
  }
  Serial.print("I2C devices found: ");
  Serial.println(count);
}
