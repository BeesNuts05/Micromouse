// Status LEDs (updated from controlTick, so they keep working during runs)
//
//   YELLOW  idle: blinks N times then pauses -> search algorithm N is selected (1-5)
//           solid during a search (slow) run
//   GREEN   solid during a speed run;  on while idle once the maze is mapped (speed run ready)
//   RED     only for the battery: flashing = getting low, solid = turn the mouse off now
//   goal reached: yellow + green flash together;  run failed / stopped: yellow + green flash fast
#pragma once
#include "hardware.h"

enum LedMode { LED_IDLE, LED_SEARCH, LED_SPEED, LED_GOAL, LED_FAIL };
static LedMode ledMode = LED_IDLE;
static uint32_t ledModeSince = 0;
static int ledBlinkCount = 1;          // algorithm number shown while idle
static bool ledMapReady = false;       // maze explored -> green on while idle
static float battFiltered = 8.0f;
static bool battWarn = false, battDead = false;

static void setLedMode(LedMode m) { ledMode = m; ledModeSince = millis(); }

static void batteryTick() {            // call about 5x a second
  float v = batteryVolts();
  battFiltered += (v - battFiltered) * 0.3f;                    // smooth out ADC noise
  if (battFiltered < LOW_BATTERY_V) battDead = true;
  else if (battFiltered > LOW_BATTERY_V + 0.3f) battDead = false;  // hysteresis
  if (battFiltered < WARN_BATTERY_V) battWarn = true;
  else if (battFiltered > WARN_BATTERY_V + 0.15f) battWarn = false;
}

static void ledTick() {
  uint32_t ms = millis();
  bool r = false, y = false, g = false;
  switch (ledMode) {
    case LED_SEARCH: y = true; break;
    case LED_SPEED:  g = true; break;
    case LED_GOAL:   y = g = (ms / 150) % 2; break;
    case LED_FAIL:   y = g = (ms / 70) % 2; break;
    default: {                                                 // idle: blink code for the algorithm
      uint32_t period = ledBlinkCount * 400 + 1200, t = ms % period;
      y = t < (uint32_t)ledBlinkCount * 400 && (t % 400) < 200;
      g = ledMapReady;
    }
  }
  if (battDead) { leds(true, false, false); return; }          // solid red only: switch off now
  if (battWarn) r = (ms / 250) % 2;                            // flashing: getting low
  leds(r, y, g);
}
