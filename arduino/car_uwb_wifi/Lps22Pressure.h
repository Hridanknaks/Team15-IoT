#pragma once

#include <Wire.h>
#include <math.h>

// Minimal I2C driver for LPS22HB (WHO_AM_I B1) and LPS22HH (B3).
// Register definitions/units: ST LPS22HB and LPS22HH datasheets.
// Uses only the ESP32 core Wire library. No Adafruit dependency is required.
class Lps22Pressure {
 public:
  bool begin(TwoWire &wire) {
    wire_ = &wire;
    for (int i = 0; i < 2; ++i) {
      address_ = uint8_t(0x5C + i);
      uint8_t id;
      if (!readRegister(0x0F, id) || (id != 0xB1 && id != 0xB3)) continue;
      // Software reset, with a bounded wait so UWB cannot hang on an absent sensor.
      if (!writeRegister(0x11, 0x04)) continue;
      const uint32_t start = millis();
      uint8_t ctrl = 0x04;
      while (uint32_t(millis() - start) < 100 && (ctrl & 0x04)) {
        if (!readRegister(0x11, ctrl)) return false;
        delay(1);
      }
      if (ctrl & 0x04) return false;
      // I2C + BDU on HB requires IF_ADD_INC=0 and individual byte reads.
      // Reading PRESS_OUT_H last releases the pressure block-data-update latch.
      if (!writeRegister(0x11, 0x00) || !writeRegister(0x10, 0x22)) return false;
      id_ = id;
      return true; // ODR=10 Hz, BDU=1, hardware low-pass disabled.
    }
    return false;
  }

  bool readPressurePa(double &pressurePa) {
    uint8_t status, xl, lo, hi;
    if (!readRegister(0x27, status) || !(status & 0x01)) return false;
    if (!readRegister(0x28, xl) || !readRegister(0x29, lo) || !readRegister(0x2A, hi)) return false;
    int32_t raw = int32_t(xl) | (int32_t(lo) << 8) | (int32_t(hi) << 16);
    if (raw & 0x800000) raw |= int32_t(0xFF000000);
    pressurePa = raw * (100.0 / 4096.0); // 4096 LSB/hPa, 100 Pa/hPa.
    return isfinite(pressurePa) && pressurePa >= 26000 && pressurePa <= 126000;
  }

  uint8_t chipId() const { return id_; }

 private:
  TwoWire *wire_ = nullptr;
  uint8_t address_ = 0, id_ = 0;
  bool writeRegister(uint8_t reg, uint8_t value) {
    wire_->beginTransmission(address_);
    wire_->write(reg);
    wire_->write(value);
    return wire_->endTransmission() == 0;
  }
  bool readRegister(uint8_t reg, uint8_t &value) {
    wire_->beginTransmission(address_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return false;
    if (wire_->requestFrom(address_, uint8_t(1)) != 1) return false;
    const int incoming = wire_->read();
    if (incoming < 0) return false;
    value = static_cast<uint8_t>(incoming);
    return true;
  }
};
