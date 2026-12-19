// Speed run with smooth turns: the path is driven as one continuous move made of
// straights and 90-degree arcs. The mouse only stops at the goal.
#pragma once
#include "motion.h"

struct Seg { bool arc; int turn; float len; float vmax; int dir; };   // turn: +1 right, -1 left
static Seg segs[MAZE_MAX * MAZE_MAX + 4];

// Build segments from a list of directions (one per cell step). The mouse starts at a cell centre
// facing dirs[0].
static int buildSegments(const int* dirs, int n) {
  int m = 0;
  auto addStraight = [&](float len, int dir) {
    if (m > 0 && !segs[m - 1].arc) { segs[m - 1].len += len; return; }
    segs[m++] = {false, 0, len, RUN_SPEED_MMS, dir};
  };
  addStraight(CELL_MM / 2, dirs[0]);                     // centre of first cell -> its edge
  for (int i = 1; i < n; i++) {
    int t = (dirs[i] - dirs[i - 1] + 4) & 3;
    if (t == 0) addStraight(CELL_MM, dirs[i]);
    else segs[m++] = {true, t == 1 ? 1 : -1, ARC_RADIUS_MM * HALF_PI, ARC_SPEED_MMS, dirs[i]};
  }
  addStraight(CELL_MM / 2, dirs[n - 1]);                 // edge of last cell -> its centre
  return m;
}

// Drive the segments. Returns false if stopped (S2).
static bool driveSegments(int m) {
  float vEnd[MAZE_MAX * MAZE_MAX + 4];
  vEnd[m - 1] = 0;                                        // backward pass: fastest speed each segment may end at
  for (int k = m - 1; k > 0; k--)
    vEnd[k - 1] = min(segs[k].vmax, sqrtf(vEnd[k] * vEnd[k] + 2 * RUN_ACCEL_MMS2 * segs[k].len));
  driveOn = true;
  float v = max(0.0f, (measL + measR) * 0.5f);
  for (int k = 0; k < m && !abortRun; k++) {
    const Seg& sg = segs[k];
    long l0 = encLeft(), r0 = encRight();
    float th0 = poseTh - angleWrap(poseTh - heading * HALF_PI);   // ideal heading at segment start
    bool turnNext = k + 1 < m && segs[k + 1].arc;
    uint32_t tp = micros(), lastMoveMs = millis();
    float lastDone = 0;
    while (!abortRun) {
      controlTick();
      uint32_t now = micros(); float dt = (now - tp) * 1e-6f;
      if (dt < 0.002f) continue;
      tp = now;
      float done = ((encLeft() - l0) + (encRight() - r0)) * 0.5f * MM_PER_COUNT;
      float rem = sg.len - done;
      // a wall ahead of the turn cell tells us exactly where the cell edge is
      if (!sg.arc && turnNext && rem < 60 && dist[S_FRONT] < 200) rem = min(rem, (float)dist[S_FRONT] - FRONT_AT_TURN_MM);
      if (k == m - 1 && dist[S_FRONT] < FRONT_WALL_MM) rem = min(rem, (float)dist[S_FRONT] - FRONT_STOP_MM);
      if (rem <= (k == m - 1 ? 0.5f : 0.0f)) break;
      if (done - lastDone > 1.0f) { lastDone = done; lastMoveMs = millis(); }
      else if (millis() - lastMoveMs > 400) { Serial.println("Stalled against a wall - wheels not turning"); stalled = abortRun = true; break; }
      v = min(min(sg.vmax, v + RUN_ACCEL_MMS2 * dt), sqrtf(vEnd[k] * vEnd[k] + 2 * RUN_ACCEL_MMS2 * max(rem, 0.0f)));
      v = max(v, k == m - 1 ? 30.0f : 60.0f);
      float steer;
      if (sg.arc) {
        float want = th0 + sg.turn * (done / ARC_RADIUS_MM);          // heading we should have by now
        steer = -HEADING_KP * (poseTh - want);
        float k2 = TRACK_MM / (2 * ARC_RADIUS_MM) * sg.turn;           // outer wheel faster
        tgtL = v * (1 + k2) + steer; tgtR = v * (1 - k2) - steer;
      } else {
        steer = -HEADING_KP * (poseTh - th0);
        bool lw = dist[S_LEFT] < SIDE_WALL_MM, rw = dist[S_RIGHT] < SIDE_WALL_MM;
        float e = 0;
        if (lw && rw) e = (dist[S_LEFT] - dist[S_RIGHT]) * 0.5f;
        else if (lw) e = dist[S_LEFT] - SIDE_CENTER_MM;
        else if (rw) e = SIDE_CENTER_MM - dist[S_RIGHT];
        float vs = max(v, 60.0f);
        steer = constrain(steer - WALL_KP * (vs / 200.0f) * e, -0.3f * vs, 0.3f * vs);
        tgtL = v + steer; tgtR = v - steer;
      }
    }
    heading = sg.dir;
  }
  stopAndSettle();
  return !abortRun;
}
