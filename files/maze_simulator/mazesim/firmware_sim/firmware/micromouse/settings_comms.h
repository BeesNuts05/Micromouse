// =====================================================================
//  COMMS - where the mouse sends what it's doing (position, cell, walls it found)
// =====================================================================
#pragma once

// 0 = off
// 1 = WiFi  - for the PC Maze Simulator (input "WiFi UDP"; join the "Micromouse" WiFi)
// 2 = Bluetooth - for the phone's Maze Tracker (beesnuts05.github.io/Micromouse)
// 3 = both
// (The PC simulator always uses its own link, whatever this says.)
#define TELEMETRY_LINK  2

#define BLE_NAME   "Micromouse"     // the name the phone looks for
