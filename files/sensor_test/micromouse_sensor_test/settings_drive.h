// =====================================================================
//  DRIVE SUBSYSTEM - motors (DRV8833), N20 100:1 wheels, encoders (x4), fan
//  Directions, wheel/encoder sizes, motor-test safety limits.
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// ---------- wheels + encoders (same values as the maze firmware's settings_drive.h) ----------
//  mm per encoder count = pi * WHEEL_DIA_MM / (ENCODER_PPR * 4 * GEAR_RATIO)   (counted x4)
//  36 mm wheel, 7 PPR, 100:1 -> 2800 counts per wheel turn -> 0.0404 mm per count
const float WHEEL_DIA_MM = 36.0f;
const float GEAR_RATIO   = 100.0f;
const float ENCODER_PPR  = 7.0f;          // pulses per MOTOR turn, per channel
const float TRACK_MM     = 82.0f;         // wheel centre to wheel centre

// flip one if a wheel spins backwards on "Forward", or its speed shows negative going forward
const bool LEFT_MOTOR_REVERSED    = false;
const bool RIGHT_MOTOR_REVERSED   = true;
const bool LEFT_ENCODER_REVERSED  = false;
const bool RIGHT_ENCODER_REVERSED = true;

// ---------- motor test ----------
const uint32_t MOTOR_TEST_MAX_MS = 5000;  // a motor / fan test stops by itself after this (safety)
const uint32_t PWM_FREQ_HZ       = 20000; // DRV8833 PWM frequency

// ---------- turn test (Turn test buttons / "turn 90" command) ----------
// The wheels keep rolling a little after the motors stop. The turn stops early by
// (wheel speed x TURN_COAST_S) so it lands on the angle. If the window says the turn
// overshoots, make this bigger; if it stops short, smaller.
const float TURN_COAST_S = 0.14f;
