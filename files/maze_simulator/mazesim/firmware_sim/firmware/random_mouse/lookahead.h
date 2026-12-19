// Long-range wall mapping: use where every sensor beam goes (front, 45s, sides, rear) to
// learn walls in cells further away, not just the walls around the current cell.
//
//  - every cell edge the beam passes through before it hits something must be OPEN
//  - where it hits, if that point sits on a wall line (not right at a post), that edge is a WALL
//
// Only edges the mouse hasn't seen yet are filled in this way; walls right next to the mouse
// are still set by senseWalls() from the close-range readings.
#pragma once
#include "maze.h"
#include "motion.h"

static int lookaheadFound = 0;     // edges learned by the last call (for the Serial log)

static void learnEdge(int x, int y, int dir, bool wall) {
  if (!inMaze(x, y) || (seenBits[x][y] & bitOf(dir))) return;   // already known: keep it
  int nx = x + DX[dir], ny = y + DY[dir];
  if (!inMaze(nx, ny)) return;                                    // outer border is always a wall
  setWall(x, y, dir, wall);
  lookaheadFound++;
}

static void rayMap(int s) {
  if (!tofOk[s]) return;
  float d = dist[s];
  if (d >= 2000) return;                                          // no valid reading
  const float C = CELL_MM;
  float a = poseTh, ca = cosf(a), sa = sinf(a);
  float lx = SENSOR_MOUNT[s][0], ly = SENSOR_MOUNT[s][1];
  float sx = poseX + lx * ca + ly * sa, sy = poseY - lx * sa + ly * ca;   // sensor position (mm)
  float ang = a + SENSOR_MOUNT[s][2] * DEG_TO_RAD, dx = sinf(ang), dy = cosf(ang);
  bool hit = d < LOOKAHEAD_MAX_MM;
  float reach = min(d, (float)LOOKAHEAD_MAX_MM) - OPEN_MARGIN_MM;  // everything before this is open

  // walk along the beam and mark the edges it crosses as open
  int ci = (int)floorf(sx / C), cj = (int)floorf(sy / C);
  for (float t = 2; t < reach; t += 2) {
    float px = sx + dx * t, py = sy + dy * t;
    int ni = (int)floorf(px / C), nj = (int)floorf(py / C);
    if (ni != ci) {                                               // crossed a vertical line x = edge
      float along = fmodf(py, C); if (along < 0) along += C;
      if (along > POST_CLEAR_MM && along < C - POST_CLEAR_MM) learnEdge(ci, cj, ni > ci ? 1 : 3, false);
      ci = ni;
    }
    if (nj != cj) {                                               // crossed a horizontal line
      float along = fmodf(px, C); if (along < 0) along += C;
      if (along > POST_CLEAR_MM && along < C - POST_CLEAR_MM) learnEdge(ci, cj, nj > cj ? 0 : 2, false);
      cj = nj;
    }
    if (!inMaze(ci, cj)) return;
  }
  if (!hit) return;

  // where the beam stopped: is it on a wall line?
  float hx = sx + dx * d, hy = sy + dy * d;
  float vx = hx - roundf(hx / C) * C, hy2 = hy - roundf(hy / C) * C;   // offset from nearest lines
  bool nearV = fabsf(vx) < 6 + WALL_HIT_TOL_MM, nearH = fabsf(hy2) < 6 + WALL_HIT_TOL_MM;
  if (nearV == nearH) return;                                     // in open space, or at a corner post
  if (nearV) {
    float along = fmodf(hy, C); if (along < 0) along += C;
    if (along < POST_CLEAR_MM || along > C - POST_CLEAR_MM) return;
    int line = (int)roundf(hx / C), row = (int)floorf(hy / C);
    learnEdge(line - 1, row, 1, true);                            // east side of the cell left of the line
  } else {
    float along = fmodf(hx, C); if (along < 0) along += C;
    if (along < POST_CLEAR_MM || along > C - POST_CLEAR_MM) return;
    int line = (int)roundf(hy / C), col = (int)floorf(hx / C);
    learnEdge(col, line - 1, 0, true);                            // north side of the cell below the line
  }
}

static int lookaheadMap() {
  lookaheadFound = 0;
#if LOOKAHEAD_MAPPING
  for (int s = 0; s < S_COUNT; s++) rayMap(s);
#endif
  return lookaheadFound;
}
