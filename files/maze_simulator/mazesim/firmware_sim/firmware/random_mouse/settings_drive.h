// =====================================================================
//  DRIVE SUBSYSTEM - motors (DRV8833), N20 100:1 wheels, encoders (x4), fan
//  Measure the calibration values on the real mouse (guide section 5 + 6).
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// ---------- wheels + encoders ----------
// mm per encoder count = pi * WHEEL_DIA_MM / (ENCODER_PPR * ENCODER_QUAD_MODE * GEAR_RATIO)
//   36 mm wheel, 7 PPR, 100:1  ->  2800 counts/rev  ->  0.0404 mm per count
// To calibrate: type 'e' in Serial (zeros the counts), push the mouse exactly 1800 mm (10 cells)
// in a straight line, type 'e' again, and put  1800 / counts  into MM_PER_COUNT_MEASURED.
#define WHEEL_DIA_MM_SET       36.0f    // wheel outside diameter (mm)
#define GEAR_RATIO_SET         100.0f   // N20 100:1
#define ENCODER_PPR_SET        7.0f     // pulses per MOTOR turn, per channel
#define ENCODER_QUAD_MODE      4        // 4 = every edge on A and B (most counts), 2 = both edges of A, 1 = rising edge of A only
#define MM_PER_COUNT_MEASURED  0.0f     // 0 = work it out from the 3 lines above; otherwise this wins

// wheel centre to wheel centre (mm). If 90-degree turns come out short, make it bigger; long, smaller.
#define TRACK_MM_SET           82.0f

// flip one if a wheel spins backwards, or its encoder counts down while driving forward
#define LEFT_MOTOR_REVERSED_SET    false
#define RIGHT_MOTOR_REVERSED_SET   true
#define LEFT_ENCODER_REVERSED_SET  false
#define RIGHT_ENCODER_REVERSED_SET true

// ---------- driving tuning ----------
#define ACCEL_MMS2_SET       1200.0f  // search run acceleration
#define RUN_ACCEL_MMS2_SET   1500.0f  // speed run acceleration
#define TURN_SPEED_MMS_SET   160.0f   // wheel speed when spinning in place
#define ARC_SPEED_MMS_SET    180.0f   // centre speed in smooth turns (keep <= ~280)
#define SPEED_KP_SET         0.0020f  // wheel speed loop
#define SPEED_KI_SET         0.010f
#define HEADING_KP_SET       260.0f   // keeps it pointing straight
#define WALL_KP_SET          2.0f     // keeps it centred between side walls

// ---------- suction fan (2nd DRV8833) ----------
#define FAN_DUTY_SET         0.60f    // suction fan, 0-1
