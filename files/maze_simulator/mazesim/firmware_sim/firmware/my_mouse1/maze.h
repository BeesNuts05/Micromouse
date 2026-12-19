// The mouse's own map of the maze + flood fill ("the thinking").
// Cells are (x, y): x = column (0 = left), y = row (0 = bottom). Directions: 0 N, 1 E, 2 S, 3 W.
#pragma once
#include "config.h"

enum { NORTH = 1, EAST = 2, SOUTH = 4, WEST = 8 };
static const int DX[4] = {0, 1, 0, -1};
static const int DY[4] = {1, 0, -1, 0};
static const char DIR_CH[4] = {'N', 'E', 'S', 'W'};

static int mazeW = MAZE_W, mazeH = MAZE_H;   // set in settings.h
static uint8_t wallBits[MAZE_MAX][MAZE_MAX];   // walls the mouse knows about
static uint8_t seenBits[MAZE_MAX][MAZE_MAX];   // sides it has looked at (wall or not)
static uint16_t floodDist[MAZE_MAX][MAZE_MAX];
static int startX = 0, startY = 0, startDir = 0;
static int goalCount = 0, goalX[16], goalY[16];
static const uint16_t UNREACHABLE = 0xFFFF;

static inline bool inMaze(int x, int y) { return x >= 0 && y >= 0 && x < mazeW && y < mazeH; }
static inline uint8_t bitOf(int dir) { return (uint8_t)(1 << dir); }

static void mapClear() {
  memset(wallBits, 0, sizeof wallBits); memset(seenBits, 0, sizeof seenBits);
  for (int x = 0; x < mazeW; x++) { wallBits[x][0] |= SOUTH; wallBits[x][mazeH - 1] |= NORTH;
                                    seenBits[x][0] |= SOUTH; seenBits[x][mazeH - 1] |= NORTH; }
  for (int y = 0; y < mazeH; y++) { wallBits[0][y] |= WEST; wallBits[mazeW - 1][y] |= EAST;
                                    seenBits[0][y] |= WEST; seenBits[mazeW - 1][y] |= EAST; }
}

static void setWall(int x, int y, int dir, bool present) {   // records both sides of the wall
  seenBits[x][y] |= bitOf(dir);
  if (present) wallBits[x][y] |= bitOf(dir); else wallBits[x][y] &= ~bitOf(dir);
  int nx = x + DX[dir], ny = y + DY[dir], back = (dir + 2) & 3;
  if (inMaze(nx, ny)) {
    seenBits[nx][ny] |= bitOf(back);
    if (present) wallBits[nx][ny] |= bitOf(back); else wallBits[nx][ny] &= ~bitOf(back);
  }
}
static inline bool hasWall(int x, int y, int dir) { return wallBits[x][y] & bitOf(dir); }
static inline bool isGoal(int x, int y) { for (int i = 0; i < goalCount; i++) if (goalX[i] == x && goalY[i] == y) return true; return false; }

// Flood fill: distance (in cells) from every cell to the target, through walls we haven't
// seen yet as if they were open. knownOnly = treat unseen walls as closed (for the speed run).
static void flood(bool toGoal, bool knownOnly = false) {
  static uint8_t qx[MAZE_MAX * MAZE_MAX], qy[MAZE_MAX * MAZE_MAX];
  int head = 0, tail = 0;
  for (int x = 0; x < mazeW; x++) for (int y = 0; y < mazeH; y++) floodDist[x][y] = UNREACHABLE;
  if (toGoal) { for (int i = 0; i < goalCount; i++) { floodDist[goalX[i]][goalY[i]] = 0; qx[tail] = goalX[i]; qy[tail++] = goalY[i]; } }
  else { floodDist[startX][startY] = 0; qx[tail] = startX; qy[tail++] = startY; }
  while (head < tail) {
    int x = qx[head], y = qy[head++];
    for (int d = 0; d < 4; d++) {
      if (hasWall(x, y, d)) continue;
      if (knownOnly && !(seenBits[x][y] & bitOf(d))) continue;
      int nx = x + DX[d], ny = y + DY[d];
      if (!inMaze(nx, ny) || floodDist[nx][ny] != UNREACHABLE) continue;
      floodDist[nx][ny] = floodDist[x][y] + 1; qx[tail] = nx; qy[tail++] = ny;
    }
  }
}

// Best way to go from (x,y): the open neighbour with the smallest flood distance.
// Ties prefer straight on, then the side we don't have to turn as far for.
static int bestDir(int x, int y, int heading) {
  int best = -1; uint16_t bestD = UNREACHABLE;
  const int order[4] = {heading, (heading + 1) & 3, (heading + 3) & 3, (heading + 2) & 3};
  for (int k = 0; k < 4; k++) {
    int d = order[k];
    if (hasWall(x, y, d)) continue;
    int nx = x + DX[d], ny = y + DY[d];
    if (!inMaze(nx, ny)) continue;
    if (floodDist[nx][ny] < bestD) { bestD = floodDist[nx][ny]; best = d; }
  }
  return best;
}
