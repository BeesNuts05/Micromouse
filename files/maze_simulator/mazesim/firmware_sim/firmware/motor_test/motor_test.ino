// Test sketch: drive both wheels, read the encoders, check counts per wheel turn.
// Expect about 2800 counts per wheel turn (N20 100:1, 7 PPR, x4) = ~34 counts per mm with 26 mm wheels.
// Lift the mouse off the table for the first try on the real robot!
#include <ESP32Encoder.h>

const uint8_t L1 = 4, L2 = 5, R1 = 6, R2 = 7;      // DRV8833 AIN1/AIN2 (left), BIN1/BIN2 (right)
ESP32Encoder encL, encR;

void drive(uint8_t a, uint8_t b, float duty) {     // + = a driven, - = b driven
  uint32_t d = (uint32_t)(fabsf(duty) * 1023);
  ledcWrite(a, duty >= 0 ? d : 0); ledcWrite(b, duty >= 0 ? 0 : d);
}

void setup() {
  Serial.begin(115200);
  for (uint8_t p : {L1, L2, R1, R2}) ledcAttach(p, 20000, 10);
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  encL.attachFullQuad(16, 17);
  encR.attachFullQuad(18, 8);
}

void loop() {
  encL.clearCount(); encR.clearCount();
  Serial.println("Both motors: IN1 driven at 50% for 1 s");
  drive(L1, L2, 0.5); drive(R1, R2, 0.5);
  for (int i = 0; i < 10; i++) { delay(100); Serial.printf("  left %6lld   right %6lld\n", (long long)encL.getCount(), (long long)encR.getCount()); }
  drive(L1, L2, 0); drive(R1, R2, 0);
  long l = encL.getCount(), r = encR.getCount();
  Serial.printf("After 1 s: left %ld counts (%.0f mm), right %ld counts (%.0f mm)\n", l, l / 34.27, r, r / 34.27);
  Serial.println("If one wheel went backwards or counts are negative, flip the *_REVERSED settings in config.h\n");
  delay(3000);
}
