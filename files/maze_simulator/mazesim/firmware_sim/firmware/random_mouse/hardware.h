// Low-level hardware: motors (DRV8833), encoders (PCNT), ToF sensors (VL53L1X via TCA9548A),
// buttons, LEDs and battery. Works on the real ESP32-S3 and in the simulator.
//
// Libraries (Arduino Library Manager):  "VL53L1X" by Pololu,  "ESP32Encoder" by Kevin Harrington
// Board: ESP32S3 Dev Module, Arduino-ESP32 core 3.x (uses ledcAttach/ledcWrite by pin)
#pragma once
#include <Wire.h>
#include <VL53L1X.h>
#include <ESP32Encoder.h>
#include "config.h"

enum SensorId { S_FRONT = 0, S_LEFT, S_RIGHT, S_LEFT45, S_RIGHT45, S_REAR, S_COUNT };
static const char* SENSOR_NAME[S_COUNT] = {"front", "left", "right", "left45", "right45", "rear"};
static const uint8_t SENSOR_CH[S_COUNT] = {MUX_CH_FRONT, MUX_CH_LEFT, MUX_CH_RIGHT, MUX_CH_LEFT45, MUX_CH_RIGHT45, MUX_CH_REAR};
static const uint8_t BUTTON_PIN[8] = {PIN_BTN_S1, PIN_BTN_S2, PIN_BTN_S3, PIN_BTN_S4, PIN_BTN_S5, PIN_BTN_S6, PIN_BTN_S7, PIN_BTN_S8};

static VL53L1X tof[S_COUNT];
static bool tofOk[S_COUNT];
static uint16_t dist[S_COUNT] = {2000, 2000, 2000, 2000, 2000, 2000};   // latest mm, 2000 = nothing seen
static ESP32Encoder encL, encR;
static float fanNow = 0;
static float dutyNowL = 0, dutyNowR = 0;

// ---------------- motors ----------------
static void driveOne(uint8_t in1, uint8_t in2, float duty) {
  duty = constrain(duty, -1.0f, 1.0f);
  uint32_t d = (uint32_t)(fabsf(duty) * PWM_MAX);
  if (duty >= 0) { ledcWrite(in1, d); ledcWrite(in2, 0); }   // DRV8833: PWM one input, other low
  else           { ledcWrite(in1, 0); ledcWrite(in2, d); }
}
static void setMotors(float left, float right) {           // -1..1, + = forward
  dutyNowL = left; dutyNowR = right;
  driveOne(PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, LEFT_MOTOR_REVERSED ? -left : left);
  driveOne(PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, RIGHT_MOTOR_REVERSED ? -right : right);
}
static void brakeMotors() {                                // both inputs high = brake
  dutyNowL = dutyNowR = 0;
  ledcWrite(PIN_MOTOR_L_IN1, PWM_MAX); ledcWrite(PIN_MOTOR_L_IN2, PWM_MAX);
  ledcWrite(PIN_MOTOR_R_IN1, PWM_MAX); ledcWrite(PIN_MOTOR_R_IN2, PWM_MAX);
}
static void setFan(float duty) { fanNow = constrain(duty, 0.0f, 1.0f); ledcWrite(PIN_FAN, (uint32_t)(fanNow * PWM_MAX)); }
static void motorsInit() {
  const uint8_t p[5] = {PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_FAN};
  for (uint8_t pin : p) ledcAttach(pin, PWM_FREQ_HZ, PWM_BITS);
  setMotors(0, 0); setFan(0);
}

// ---------------- encoders ----------------
static void encodersInit() {
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
#if ENCODER_QUAD_MODE == 4
  encL.attachFullQuad(PIN_ENC_L_A, PIN_ENC_L_B);    // x4: every edge on A and B (PCNT hardware)
  encR.attachFullQuad(PIN_ENC_R_A, PIN_ENC_R_B);
#elif ENCODER_QUAD_MODE == 2
  encL.attachHalfQuad(PIN_ENC_L_A, PIN_ENC_L_B);    // x2: both edges of A
  encR.attachHalfQuad(PIN_ENC_R_A, PIN_ENC_R_B);
#else
  encL.attachSingleEdge(PIN_ENC_L_A, PIN_ENC_L_B);  // x1: rising edge of A
  encR.attachSingleEdge(PIN_ENC_R_A, PIN_ENC_R_B);
#endif
  encL.clearCount(); encR.clearCount();
}
static long encLeft()  { long c = (long)encL.getCount(); return LEFT_ENCODER_REVERSED ? -c : c; }
static long encRight() { long c = (long)encR.getCount(); return RIGHT_ENCODER_REVERSED ? -c : c; }

// ---------------- distance sensors ----------------
static void muxSelect(uint8_t ch) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << ch);
  Wire.endTransmission();
}
static int sensorsInit() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);
  int ok = 0;
  for (int i = 0; i < S_COUNT; i++) {
    muxSelect(SENSOR_CH[i]);
    tof[i].setBus(&Wire);
    tof[i].setTimeout(60);
    tofOk[i] = tof[i].init();
    if (!tofOk[i]) { Serial.printf("ToF %-7s (mux ch %d): NOT FOUND\n", SENSOR_NAME[i], SENSOR_CH[i]); continue; }
    tof[i].setDistanceMode(VL53L1X::Short);          // best for maze walls (< 1.3 m)
    tof[i].setMeasurementTimingBudget(20000);         // 20 ms per reading
    tof[i].startContinuous(25);
    ok++;
  }
  return ok;
}
static void sensorsPoll() {                           // grab any new readings (non-blocking)
  for (int i = 0; i < S_COUNT; i++) {
    if (!tofOk[i]) continue;
    muxSelect(SENSOR_CH[i]);
    if (!tof[i].dataReady()) continue;
    uint16_t r = tof[i].read(false);
    uint8_t st = tof[i].ranging_data.range_status;
    bool ok = st == VL53L1X::RangeValid || st == VL53L1X::RangeValidMinRangeClipped;
    dist[i] = ok ? (uint16_t)constrain(r * SENSOR_GAIN[i] + SENSOR_OFFSET[i], 0.0f, 2000.0f) : 2000;   // calibration from settings.h
  }
}

// ---------------- buttons, LEDs, battery ----------------
static void ioInit() {
  for (uint8_t p : BUTTON_PIN) pinMode(p, INPUT_PULLUP);
  pinMode(PIN_LED_RED, OUTPUT); pinMode(PIN_LED_YELLOW, OUTPUT); pinMode(PIN_LED_GREEN, OUTPUT);
  analogReadResolution(12);
}
static bool buttonDown(int s) { return digitalRead(BUTTON_PIN[s - 1]) == LOW; }   // s = 1..8
static void leds(bool r, bool y, bool g) {
  digitalWrite(PIN_LED_RED, r); digitalWrite(PIN_LED_YELLOW, y); digitalWrite(PIN_LED_GREEN, g);
}
static float batteryVolts() { return analogReadMilliVolts(PIN_VBAT) / 1000.0f / VBAT_RATIO; }
