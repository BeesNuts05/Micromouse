// Fake ESP32 Wire (I2C). Only the TCA9548A multiplexer (0x70) and the VL53L1X
// sensors behind it exist, wired exactly like the Micromouse schematic (SDA 13, SCL 14).
#pragma once
#include "Arduino.h"
class TwoWire {
 public:
  bool begin(int sda = -1, int scl = -1, uint32_t frequency = 0);
  void end() {}
  bool setPins(int sda, int scl) { sda_ = sda; scl_ = scl; return true; }
  bool setClock(uint32_t f) { (void)f; return true; }
  void setTimeOut(uint16_t) {}
  void beginTransmission(uint8_t address);
  void beginTransmission(int address) { beginTransmission((uint8_t)address); }
  size_t write(uint8_t b);
  size_t write(const uint8_t* data, size_t n) { for (size_t i = 0; i < n; i++) write(data[i]); return n; }
  uint8_t endTransmission(bool sendStop = true);
  uint8_t requestFrom(uint8_t address, uint8_t quantity, bool sendStop = true);
  uint8_t requestFrom(int address, int quantity) { return requestFrom((uint8_t)address, (uint8_t)quantity); }
  int available();
  int read();
  // simulator internals
  int sda_ = -1, scl_ = -1; bool started_ = false;
  uint8_t addr_ = 0; uint8_t txbuf_[32]; int txn_ = 0; int rxn_ = 0;
  bool busOk() const;
};
extern TwoWire Wire;
extern TwoWire Wire1;
