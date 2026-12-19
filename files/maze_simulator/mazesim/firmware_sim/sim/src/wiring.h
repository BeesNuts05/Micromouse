// The "real hardware" the simulator pretends to be. These values come from the Micromouse
// schematic (schematic2_0) and CAD drawing, NOT from your firmware's config.h - so if the
// sketch uses the wrong pin, the simulated mouse misbehaves just like the real one would.
#pragma once
namespace wiring {
// ESP32-S3 GPIO numbers, traced from the schematic
constexpr int MOTOR_L_IN1 = 4, MOTOR_L_IN2 = 5;   // MOTOR_HBRIDGE AIN1/AIN2 -> LEFTMOTOR
constexpr int MOTOR_R_IN1 = 6, MOTOR_R_IN2 = 7;   // MOTOR_HBRIDGE BIN1/BIN2 -> RIGHTMOTOR
constexpr int FAN_IN1 = 15, FAN_IN2 = -1;         // FAN_HBRIDGE AIN1 (AIN2 not connected)
constexpr int ENC_L_A = 16, ENC_L_B = 17;         // LEFTENCODER pins 2/3
constexpr int ENC_R_A = 18, ENC_R_B = 8;          // RIGHTENCODER pins 2/3
constexpr int I2C_SDA = 13, I2C_SCL = 14;         // to TCA9548A (Adafruit 2717)
constexpr int MUX_ADDR = 0x70, VL53_ADDR = 0x29;
// mux channel -> sensor: 0 FRONT, 1 LEFT, 2 RIGHT, 3 LEFT45, 4 RIGHT45, 5 REAR
constexpr int MUX_SENSOR[8] = {0, 1, 2, 3, 4, 5, -1, -1};
constexpr int BUTTON[8] = {1, 42, 41, 40, 12, 47, 21, 39};  // S1..S8, switch to GND, no external pull-up
constexpr int LED_RED = 11, LED_YELLOW = 10, LED_GREEN = 9; // through R3 / R2 / R1, active HIGH
constexpr int VBAT = 2;                            // R4 100k / R5 47k divider (+ C1)
constexpr double VBAT_RATIO = 47.0 / 147.0;

// How the motors and encoders are physically mounted. Mirror-image wheels mean the right
// motor and right encoder run "backwards" compared to the left. Flip these if the real mouse
// differs once you test it.
constexpr bool RIGHT_MOTOR_MIRRORED = true;    // right wheel goes forward when BIN2 is driven
constexpr bool RIGHT_ENCODER_MIRRORED = true;  // right encoder counts down when driving forward

// Drivetrain: N20 100:1, 6 V rail (S18V20F6), A/B encoder on the motor shaft, 26 mm wheels
constexpr double GEAR_RATIO = 100.0;
constexpr double ENCODER_PPR = 7.0;            // pulses per MOTOR revolution per channel (typical N20)
constexpr double NO_LOAD_RPM = 300.0;          // at the wheel, 6 V
constexpr double LOADED_FRACTION = 0.85;       // speed under the mouse's weight
constexpr double MOTOR_GAIN_L = 1.00, MOTOR_GAIN_R = 0.97;  // real motors never match exactly
constexpr double WHEEL_DIA_MM = 36.0;            // the simulated mouse's REAL wheel (settings.h is what the firmware believes)
constexpr double TRACK_MM = 82.0;              // wheel centre to wheel centre

// Body (mm, origin = axle centre, +y forward), from the CAD drawing
constexpr double BOT_WIDTH = 90.16, BOT_LENGTH = 118.84, AXLE_FROM_FRONT = 69.6, NOSE_ROUND = 32.0;
struct SensorMount { double x, y, angle_deg; };
constexpr SensorMount SENSOR[6] = {
    {0.0, 69.6, 0}, {-45.0, 38.0, -90}, {45.0, 38.0, 90},
    {-33.0, 60.0, -45}, {33.0, 60.0, 45}, {0.0, -49.2, 180}};
}  // namespace wiring
