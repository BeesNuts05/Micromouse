// =====================================================================
//  SENSOR SUBSYSTEM - six VL53L1X on the TCA9548A mux
//  Calibration, wall thresholds, sensor timing, mounting positions. All mm.
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// ---------- distance sensor calibration ----------
//  mm = raw * SENSOR_SCALE + SENSOR_OFFSET_MM
//  Hold a flat wall a known distance from a sensor's face (e.g. 100 mm), read its
//  "Raw" number in the PC window, then OFFSET = known - raw * SCALE.
//  Shortcut: type  cal 100  in the Serial Monitor (or the window's command box) with a
//  wall 100 mm from the sensors; it prints a ready-made offset line to paste here.
//  Same names and meaning as the maze firmware's settings_sensors.h - copy them over when done.
const int   SENSOR_OFFSET_MM[6] = {    0,    0,    0,    0,    0,    0 };
const float SENSOR_SCALE[6]     = { 1.00, 1.00, 1.00, 1.00, 1.00, 1.00 };

// ---------- wall detection ----------
// A calibrated reading closer than this (mm) counts as a wall.
//                                  front  left  right  l45   r45   rear
const int   WALL_THRESHOLD_MM[6] = {  100,  120,  120,  200,  200,  100 };

// ---------- distance sensor setup ----------
const char     DIST_MODE        = 'S';   // 'S' Short (to 1300 mm, best for walls), 'M' Medium (3000 mm), 'L' Long (4000 mm)
const uint32_t TIMING_BUDGET_MS = 20;    // per reading. Short: 20+, Medium/Long: 33+. Longer = less noise, slower

// ---------- where each sensor sits (only used to draw the mouse on the PC) ----------
// x mm (+ = right), y mm (+ = forward) from the axle centre, angle deg (0 = forward, +90 = right)
const float SENSOR_MOUNT_MM[6][3] = {
  {   0.0f,  69.6f,    0 },   // front
  { -45.0f,  38.0f,  -90 },   // left
  {  45.0f,  38.0f,   90 },   // right
  { -33.0f,  60.0f,  -45 },   // left45
  {  33.0f,  60.0f,   45 },   // right45
  {   0.0f, -49.2f,  180 },   // rear
};
