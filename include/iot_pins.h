#pragma once
#include <Arduino.h>

// Pin map, ESP32 DevKit V1. Avoid GPIO 6-11 (flash).

namespace IoTPins {
  // Outputs
  constexpr uint8_t LED        = 2;    // red LED + onboard LED
  constexpr uint8_t LED2       = 15;   // extra LED
  constexpr uint8_t LED3       = 4;    // extra LED
  constexpr uint8_t LEDS[]     = {LED, LED2, LED3};   // all light together
  constexpr uint8_t BUZZER     = 27;   // passive buzzer

  // Digital inputs
  constexpr uint8_t BOOT_BUTTON = 0;   // onboard, LOW = pressed
  constexpr uint8_t PIR        = 26;   // HIGH = motion
  constexpr uint8_t CAM_DETECT = 25;   // ESP32-CAM, HIGH = animal

  // I2C
  constexpr uint8_t I2C_SDA    = 21;
  constexpr uint8_t I2C_SCL    = 22;
  constexpr uint8_t BMP280_ADDR  = 0x76;
  constexpr uint8_t MPU6050_ADDR = 0x68;
  constexpr uint8_t BH1750_ADDR  = 0x23;  // 0x5C if ADDR is HIGH

  // SPI (OLED)
  constexpr uint8_t SPI_SCK    = 18;
  constexpr uint8_t SPI_MISO   = 19;   // unused
  constexpr uint8_t SPI_MOSI   = 23;
  constexpr uint8_t OLED_CS    = 5;
  constexpr uint8_t OLED_DC    = 16;
  constexpr uint8_t OLED_RST   = 17;
}
