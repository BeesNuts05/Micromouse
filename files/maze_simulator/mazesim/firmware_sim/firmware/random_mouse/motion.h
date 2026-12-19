// Motion: odometry, wheel speed control, driving straight, turning in place.
#pragma once
#include "hardware.h"
#include "maze.h"

static void telemetryTick();   // in telemetry.h
#include "leds.h"

// where the mouse thinks it is (mm from the maze's bottom-left corner; heading rad, 0 = north, clockwise +)
static float poseX = 0, poseY = 0, poseTh = 0;
static int cellX = 0, cellY = 0, heading = 0;      // current cell and direction (0 N, 1 E, 2 S, 3 W)

static long lastEncL = 0, lastEncR = 0;
static uint32_t lastCtrlUs = 0, lastSensUs = 0, lastBattMs = 0, lastLedMs = 0;
static float measL = 0, measR = 0;                  // measured wheel speeds, mm/s
static float tgtL = 0, tgtR = 0, intL = 0, intR = 0;
static bool driveOn = false;
static volatile bool abortRun = false;
static bool stalled = false;                       // a move got pinned on a wall: the run stops
static float lastVolts = 8.0f;

static float angleWrap(float a) { while (a > PI) a -= 2 * PI; while (a < -PI) a += 2 * PI; return a; }

static void resetControl() {
  lastEncL = encLeft(); lastEncR = encRight();
  intL = intR = measL = measR = tgtL = tgtR = 0;
  lastCtrlUs = micros();
}

// Call this as often as possible. Every 2 ms: odometry + wheel speed PI loop.
static void controlTick() {
  uint32_t now = micros();
  if (now - lastSensUs >= 8000) { lastSensUs = now; sensorsPoll(); }
  if (now - lastCtrlUs < 2000) return;
  float dt = (now - lastCtrlUs) * 1e-6f; lastCtrlUs = now;

  long l = encLeft(), r = encRight();
  float dl = (l - lastEncL) * MM_PER_COUNT, dr = (r - lastEncR) * MM_PER_COUNT;
  lastEncL = l; lastEncR = r;
  measL += (dl / dt - measL) * 0.5f;
  measR += (dr / dt - measR) * 0.5f;

  float dth = (dl - dr) / TRACK_MM, ds = (dl + dr) * 0.5f, mid = poseTh + dth * 0.5f;
  poseX += sinf(mid) * ds; poseY += cosf(mid) * ds; poseTh += dth;

  if (driveOn) {
    float eL = tgtL - measL, eR = tgtR - measR;
    intL = constrain(intL + eL * dt, -40.0f, 40.0f);
    intR = constrain(intR + eR * dt, -40.0f, 40.0f);
    setMotors(tgtL / VMAX_MMS + SPEED_KP * eL + SPEED_KI * intL,
              tgtR / VMAX_MMS + SPEED_KP * eR + SPEED_KI * intR);
  }
  uint32_t ms = millis();
  if (ms - lastBattMs >= 200) { lastBattMs = ms; batteryTick(); lastVolts = battFiltered; }
  if (battDead) abortRun = true;                 // flat battery: stop whatever we're doing
  if (ms - lastLedMs >= 20) { lastLedMs = ms; ledTick(); }
  if (buttonDown(2)) abortRun = true;            // S2 = stop
  telemetryTick();
}

static void waitMs(uint32_t ms) { uint32_t t0 = millis(); while (millis() - t0 < ms) controlTick(); }

static void stopAndSettle(uint32_t maxMs = 150) {
  tgtL = tgtR = 0; uint32_t t0 = millis();
  while (millis() - t0 < maxMs) { controlTick(); if (millis() - t0 > 40 && fabsf(measL) < 5 && fabsf(measR) < 5) break; }
  driveOn = false; brakeMotors(); waitMs(30); setMotors(0, 0);
  intL = intR = 0;
}

// Drive straight for `mm`, keeping the heading and centring between side walls.
static bool moveStraight(float mm, float vmax) {
  driveOn = true;
  long l0 = encLeft(), r0 = encRight();
  float v = max(0.0f, (measL + measR) * 0.5f);
  uint32_t tp = micros(), lastMoveMs = millis();
  float lastDone = 0;
  while (!abortRun) {
    controlTick();
    uint32_t now = micros(); float dt = (now - tp) * 1e-6f;
    if (dt < 0.002f) continue;
    tp = now;
    float done = ((encLeft() - l0) + (encRight() - r0)) * 0.5f * MM_PER_COUNT;
    float rem = mm - done;
    // wall ahead: the front sensor knows exactly how far is left (stops us short of it, never into it)
    if (dist[S_FRONT] < FRONT_WALL_MM) rem = min(rem, (float)dist[S_FRONT] - FRONT_STOP_MM);
    if (rem <= 0.5f) break;
    // stalled (pinned on a wall/post): wheels aren't turning, so give up instead of pushing forever
    if (done - lastDone > 1.0f) { lastDone = done; lastMoveMs = millis(); }
    else if (millis() - lastMoveMs > 400) { stalled = abortRun = true; Serial.println("Stalled against a wall - wheels not turning"); break; }
    v = min(min(vmax, v + ACCEL_MMS2 * dt), sqrtf(2 * ACCEL_MMS2 * rem));
    v = max(v, 30.0f);

    float herr = angleWrap(poseTh - heading * HALF_PI);        // + = pointing too far right
    float steer = -HEADING_KP * herr;
    bool lw = dist[S_LEFT] < SIDE_WALL_MM, rw = dist[S_RIGHT] < SIDE_WALL_MM;
    float e = 0;                                              // + = too close to the right wall
    if (lw && rw) e = (dist[S_LEFT] - dist[S_RIGHT]) * 0.5f;
    else if (lw) e = dist[S_LEFT] - SIDE_CENTER_MM;
    else if (rw) e = SIDE_CENTER_MM - dist[S_RIGHT];
    // wall centring per mm travelled (not per second), and never more than 30% of the forward speed,
    // so a bad side reading at a wall end can't swing a slow mouse sideways
    float vs = max(v, 60.0f);
    steer -= WALL_KP * (vs / 200.0f) * e;
    steer = constrain(steer, -0.3f * vs, 0.3f * vs);
    tgtL = v + steer; tgtR = v - steer;
  }
  return !abortRun;
}

// Creep forward/back until the front sensor says we're centred in the cell.
static void alignToFrontWall() {
  if (dist[S_FRONT] >= FRONT_WALL_MM) return;
  driveOn = true; uint32_t t0 = millis();
  while (millis() - t0 < 700 && !abortRun) {
    controlTick();
    float e = (float)dist[S_FRONT] - FRONT_STOP_MM;
    if (fabsf(e) < 1.5f) break;
    float v = constrain(e * 4.0f, -60.0f, 60.0f);
    float steer = -0.5f * HEADING_KP * angleWrap(poseTh - heading * HALF_PI);
    tgtL = v + steer; tgtR = v - steer;
  }
  stopAndSettle();
}

// Turn in place to face direction newHeading (0..3).
static bool turnTo(int newHeading) {
  int diff = (newHeading - heading + 4) & 3;
  if (diff == 0) return true;
  float rel = diff == 1 ? HALF_PI : diff == 3 ? -HALF_PI : PI;
  float targetTh = poseTh + rel - angleWrap(poseTh - heading * HALF_PI);
  heading = newHeading;
  driveOn = true;
  float v = 0; uint32_t tp = micros(), t0 = millis();
  while (!abortRun && millis() - t0 < 2000) {
    controlTick();
    uint32_t now = micros(); float dt = (now - tp) * 1e-6f;
    if (dt < 0.002f) continue;
    tp = now;
    float err = targetTh - poseTh;
    if (fabsf(err) < 0.01f) break;
    float rem = fabsf(err) * TRACK_MM * 0.5f;                // arc each wheel still has to roll
    v = min(min(TURN_SPEED_MMS, v + ACCEL_MMS2 * dt), sqrtf(2 * ACCEL_MMS2 * rem));
    v = max(v, 25.0f);
    float s = err > 0 ? 1.0f : -1.0f;                        // + = clockwise (right)
    tgtL = s * v; tgtR = -s * v;
  }
  stopAndSettle();
  return !abortRun;
}
