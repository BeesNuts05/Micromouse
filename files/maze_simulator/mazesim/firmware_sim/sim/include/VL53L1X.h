// Fake Pololu VL53L1X library (same API as "VL53L1X by Pololu" in the Arduino Library Manager).
// Each call talks to the sensor on the TCA9548A channel that is currently selected,
// so the usual "select mux channel, then use the sensor" code works unchanged.
#pragma once
#include "Arduino.h"
#include "Wire.h"
class VL53L1X {
 public:
  enum DistanceMode { Short, Medium, Long, Unknown };
  enum RangeStatus : uint8_t {
    RangeValid = 0, SigmaFail = 1, SignalFail = 2, RangeValidMinRangeClipped = 3,
    OutOfBoundsFail = 4, HardwareFail = 5, RangeValidNoWrapCheckFail = 6,
    WrapTargetFail = 7, XtalkSignalFail = 9, SynchronizationInt = 10,
    MinRangeFail = 13, None = 255 };
  struct RangingData { uint16_t range_mm; RangeStatus range_status;
                       float peak_signal_count_rate_MCPS; float ambient_count_rate_MCPS; };
  RangingData ranging_data{};
  uint8_t last_status = 0;

  VL53L1X() {}
  void setBus(TwoWire* bus) { bus_ = bus; }
  TwoWire* getBus() { return bus_; }
  void setAddress(uint8_t a) { address_ = a; }
  uint8_t getAddress() { return address_; }
  bool init(bool io_2v8 = true);
  bool setDistanceMode(DistanceMode mode);
  DistanceMode getDistanceMode() { return mode_; }
  bool setMeasurementTimingBudget(uint32_t budget_us);
  uint32_t getMeasurementTimingBudget() { return budget_us_; }
  void setROISize(uint8_t, uint8_t) {}
  void setROICenter(uint8_t) {}
  void startContinuous(uint32_t period_ms);
  void stopContinuous();
  uint16_t read(bool blocking = true);
  uint16_t readRangeContinuousMillimeters(bool blocking = true) { return read(blocking); }
  uint16_t readSingle(bool blocking = true);
  uint16_t readRangeSingleMillimeters(bool blocking = true) { return readSingle(blocking); }
  bool dataReady();
  static const char* rangeStatusToString(RangeStatus status);
  void setTimeout(uint16_t timeout) { timeout_ms_ = timeout; }
  uint16_t getTimeout() { return timeout_ms_; }
  bool timeoutOccurred() { bool t = did_timeout_; did_timeout_ = false; return t; }
 private:
  int channel();          // which physical sensor (mux channel) this call reaches, -1 if none
  TwoWire* bus_ = &Wire;
  uint8_t address_ = 0x29;
  DistanceMode mode_ = Long;
  uint32_t budget_us_ = 50000;
  uint16_t timeout_ms_ = 0;
  bool did_timeout_ = false;
};
