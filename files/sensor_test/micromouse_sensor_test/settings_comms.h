// =====================================================================
//  COMMS - Bluetooth (BLE) / USB Serial link to the PC window
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// Bluetooth name the PC app looks for
const char* DEVICE_NAME = "Micromouse";

const uint32_t SEND_EVERY_MS = 50;   // how often a data line goes to the PC (20 - 1000)
