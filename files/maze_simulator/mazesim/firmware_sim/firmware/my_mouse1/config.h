// =====================================================================
//  Micromouse - configuration
//  Pins are from the team schematic (ESP32-S3-WROOM-1).
// =====================================================================
#pragma once
#include "settings.h"   // maze size, start, goal and run speeds live there

// ---------------- pins ----------------
#define PIN_MOTOR_L_IN1   4    // MOTOR_HBRIDGE (DRV8833) AIN1 -> left motor
#define PIN_MOTOR_L_IN2   5    // AIN2
#define PIN_MOTOR_R_IN1   6    // BIN1 -> right motor
#define PIN_MOTOR_R_IN2   7    // BIN2
#define PIN_FAN          15    // FAN_HBRIDGE AIN1 (AIN2 not connected: fan only runs one way)

#define PIN_ENC_L_A      16    // LEFTENCODER pin 2
#define PIN_ENC_L_B      17    // LEFTENCODER pin 3
#define PIN_ENC_R_A      18    // RIGHTENCODER pin 2
#define PIN_ENC_R_B       8    // RIGHTENCODER pin 3

#define PIN_I2C_SDA      13    // to TCA9548A multiplexer
#define PIN_I2C_SCL      14
#define MUX_ADDR       0x70    // A0-A2 not connected -> 0x70
#define MUX_CH_FRONT      0    // FRONT_SENSOR
#define MUX_CH_LEFT       1    // LEFT_SENSOR
#define MUX_CH_RIGHT      2    // RIGHT_SENSOR
#define MUX_CH_LEFT45     3    // LEFT45_SENSOR
#define MUX_CH_RIGHT45    4    // RIGHT45_SENSOR
#define MUX_CH_REAR       5    // REAR_SENSOR

// push buttons switch to GND - use INPUT_PULLUP (there are no pull-up resistors on the board)
#define PIN_BTN_S1        1    // start search run
#define PIN_BTN_S2       42    // abort / stop
#define PIN_BTN_S3       41    // speed run (after a search)
#define PIN_BTN_S4       40    // forget the maze map
#define PIN_BTN_S5       12
#define PIN_BTN_S6       47
#define PIN_BTN_S7       21
#define PIN_BTN_S8       39

#define PIN_LED_RED      11    // through R3 (220)
#define PIN_LED_YELLOW   10    // through R2 (220)
#define PIN_LED_GREEN     9    // through R1 (100)

#define PIN_VBAT          2    // R4 100k / R5 47k divider
#define VBAT_RATIO   (47.0f / 147.0f)
// battery warning levels: settings.h

// ---------------- drivetrain ----------------
#define PWM_FREQ_HZ    20000
#define PWM_BITS          10
#define PWM_MAX     ((1 << PWM_BITS) - 1)
// (all the numbers here come from settings.h)
constexpr float WHEEL_DIA_MM   = WHEEL_DIA_MM_SET;
constexpr float GEAR_RATIO     = GEAR_RATIO_SET;
constexpr float ENCODER_PPR    = ENCODER_PPR_SET;
constexpr float COUNTS_PER_REV = ENCODER_PPR * ENCODER_QUAD_MODE * GEAR_RATIO;   // 2800 at x4
constexpr float MM_PER_COUNT   = MM_PER_COUNT_MEASURED > 0 ? MM_PER_COUNT_MEASURED
                                                           : 3.14159265f * WHEEL_DIA_MM / COUNTS_PER_REV;
constexpr float TRACK_MM       = TRACK_MM_SET;
constexpr float VMAX_MMS       = 255.0f / 60.0f * 3.14159265f * WHEEL_DIA_MM;  // 100% duty under load (~300 rpm * 85%)

constexpr bool LEFT_MOTOR_REVERSED    = LEFT_MOTOR_REVERSED_SET;
constexpr bool RIGHT_MOTOR_REVERSED   = RIGHT_MOTOR_REVERSED_SET;
constexpr bool LEFT_ENCODER_REVERSED  = LEFT_ENCODER_REVERSED_SET;
constexpr bool RIGHT_ENCODER_REVERSED = RIGHT_ENCODER_REVERSED_SET;

// ---------------- maze ----------------
constexpr float CELL_MM = 180.0f;
#define MAZE_MAX 32

// ---------------- driving / tuning ----------------
constexpr float SEARCH_SPEED_MMS = SLOW_RUN_SPEED;    // set in settings.h
constexpr float RUN_SPEED_MMS    = SPEED_RUN_SPEED;   // set in settings.h
constexpr float ACCEL_MMS2       = ACCEL_MMS2_SET;
constexpr float TURN_SPEED_MMS   = TURN_SPEED_MMS_SET;
constexpr float SPEED_KP = SPEED_KP_SET, SPEED_KI = SPEED_KI_SET;
constexpr float HEADING_KP = HEADING_KP_SET;
constexpr float WALL_KP    = WALL_KP_SET;
constexpr float FAN_DUTY   = FAN_DUTY_SET;

// ---------------- maze solving ----------------
// algorithm choice, smooth turns, explore-for-best and lookahead switches: settings.h

// speed run with smooth 90-degree turns (arcs between cell edges instead of stop-and-spin)
constexpr float ARC_RADIUS_MM   = CELL_MM / 2;  // 90 mm: enter at one cell edge, leave at the next
constexpr float ARC_SPEED_MMS   = ARC_SPEED_MMS_SET;
constexpr float RUN_ACCEL_MMS2  = RUN_ACCEL_MMS2_SET;
constexpr int   FRONT_AT_TURN_MM = FRONT_AT_TURN_MM_SET;

// long-range wall mapping (lookahead.h): learn walls further away from where each beam goes
constexpr float LOOKAHEAD_MAX_MM = 700.0f;  // only trust readings out to this distance
constexpr float POST_CLEAR_MM    = 20.0f;   // ignore beam crossings/hits this close to a post
constexpr float WALL_HIT_TOL_MM  = 12.0f;   // how close to a wall face a hit must land
constexpr float OPEN_MARGIN_MM   = 25.0f;   // edges this close before the hit aren't marked open
// where each sensor sits: x (mm, + = right), y (mm, + = forward) from the axle centre, angle (deg)
// order: front, left, right, left45, right45, rear
constexpr float SENSOR_MOUNT[6][3] = SENSOR_MOUNT_SET;
constexpr int   SENSOR_OFFSET[6]   = SENSOR_OFFSET_MM;
constexpr float SENSOR_GAIN[6]     = SENSOR_SCALE;

// sensor thresholds (mm, as measured from each sensor's face)
constexpr int SIDE_WALL_MM   = SIDE_WALL_MM_SET;
constexpr int SIDE_CENTER_MM = SIDE_CENTER_MM_SET;
constexpr int FRONT_WALL_MM  = FRONT_WALL_MM_SET;
constexpr int FRONT_STOP_MM  = FRONT_STOP_MM_SET;
