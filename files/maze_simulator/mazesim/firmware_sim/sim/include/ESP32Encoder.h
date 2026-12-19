// Fake "ESP32Encoder" library (Kevin Harrington) - uses the ESP32-S3 PCNT hardware on the real mouse.
// Counts come from the simulated wheels if you attach the pins the schematic uses.
#pragma once
#include "Arduino.h"
enum puType { up, down, none };
enum encType { single, half, full };
class ESP32Encoder {
 public:
  static puType useInternalWeakPullResistors;
  ESP32Encoder(bool always_interrupt = false, void* enc_isr_cb = nullptr, void* arg = nullptr) { (void)always_interrupt; (void)enc_isr_cb; (void)arg; }
  void attachHalfQuad(int aPin, int bPin) { attach(aPin, bPin, 2); }
  void attachFullQuad(int aPin, int bPin) { attach(aPin, bPin, 4); }
  void attachSingleEdge(int aPin, int bPin) { attach(aPin, bPin, 1); }
  int64_t getCount();
  int64_t clearCount();
  int64_t setCount(int64_t value);
  int64_t pauseCount() { paused_ = true; return getCount(); }
  int64_t resumeCount() { paused_ = false; return getCount(); }
  void setFilter(uint16_t) {}
  bool isAttached() { return wheel_ >= 0; }
 private:
  void attach(int a, int b, int mult);
  int wheel_ = -1;          // 0 = left, 1 = right, -1 = pins not wired to an encoder
  int sign_ = 1, mult_ = 4;
  double offset_ = 0; bool paused_ = false; double pausedAt_ = 0;
};
