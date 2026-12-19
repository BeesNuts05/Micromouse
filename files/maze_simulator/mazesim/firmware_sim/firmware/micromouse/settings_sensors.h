// =====================================================================
//  SENSOR SUBSYSTEM - six VL53L1X on the TCA9548A mux
//  Calibration (mm = raw * SCALE + OFFSET), mounting positions, wall thresholds.
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// ---------- distance sensors ----------
// order everywhere below: front, left, right, left45, right45, rear
// Each reading is corrected:  mm = raw * SCALE + OFFSET.  Type 'd' in Serial to see corrected readings.
// To calibrate: hold a wall at a known distance from a sensor, compare, adjust OFFSET (and SCALE if it drifts with range).
#define SENSOR_OFFSET_MM  {  0,    0,    0,    0,    0,    0 }
#define SENSOR_SCALE      { 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f }

// where each sensor sits: x (mm, + = right), y (mm, + = forward) from the axle centre, angle (deg)
#define SENSOR_MOUNT_SET  { {0.0f, 69.6f, 0}, {-45.0f, 38.0f, -90}, {45.0f, 38.0f, 90}, \
                            {-33.0f, 60.0f, -45}, {33.0f, 60.0f, 45}, {0.0f, -49.2f, 180} }

// wall-detection thresholds (mm, corrected readings)
#define SIDE_WALL_MM_SET     120   // left/right wall there if closer than this
#define SIDE_CENTER_MM_SET   33    // left/right reading when centred in a cell
#define FRONT_WALL_MM_SET    100   // wall straight ahead if closer than this
#define FRONT_STOP_MM_SET    14    // front reading when the axle is on the cell centre (park the mouse centred, type 'd')
#define FRONT_AT_TURN_MM_SET 104   // front reading at the cell edge, where a smooth turn starts
