// =====================================================================
//  POWER SUBSYSTEM - 2S LiPo battery
//  Battery warning levels (read through the 100k/47k divider on GPIO 2).
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// ---------- battery (2S LiPo) ----------
#define WARN_BATTERY_V       7.0f     // red LED flashes
#define LOW_BATTERY_V        6.6f     // red LED solid, motors stop
