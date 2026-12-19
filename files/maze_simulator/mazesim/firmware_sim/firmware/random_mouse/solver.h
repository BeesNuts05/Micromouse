// Maze-solving algorithms. Pick one in config.h (SEARCH_ALGORITHM), with S5, or over Serial (1-5).
//
//   1  Flood fill            - recompute every cell's distance to the target at every step (simple, robust)
//   2  Modified flood fill   - only re-check cells affected by newly found walls (much less work per step;
//                              what most competition mice use)
//   3  Weighted flood        - Dijkstra where turning costs extra, so it prefers long straights
//                              (good with smooth turns / fast speed runs)
//   4  Left-hand follower    - keep the left wall: no map needed, but can't reach an "island" goal
//   5  Right-hand follower   - same, keeping the right wall
//   6  Random explorer       - no plan at all: at every cell it picks a random open way, preferring
//                              cells it has visited the least (Tremaux rule), so it always finds the goal
//
// Every algorithm still records walls, and the flood numbers are kept up to date for the
// simulator's "Mouse's map" view.
#pragma once
#include "maze.h"
#include "motion.h"

enum Algo { ALGO_FLOOD = 0, ALGO_MOD_FLOOD, ALGO_WEIGHTED, ALGO_LEFT_HAND, ALGO_RIGHT_HAND, ALGO_RANDOM, ALGO_COUNT };
static const char* ALGO_NAME[ALGO_COUNT] = {"Flood fill", "Modified flood fill", "Weighted flood (fewer turns)",
                                            "Left-hand wall follower", "Right-hand wall follower",
                                            "Random explorer"};
static int searchAlgo = SEARCH_ALGORITHM;

static inline bool isTarget(int x, int y, bool toGoal) { return toGoal ? isGoal(x, y) : (x == startX && y == startY); }
static inline bool edgeOpen(int x, int y, int d, bool knownOnly) {
  if (hasWall(x, y, d)) return false;
  if (knownOnly && !(seenBits[x][y] & bitOf(d))) return false;
  return inMaze(x + DX[d], y + DY[d]);
}

// ---------------------------------------------------------------- modified flood fill
static bool modReady = false, modToGoal = true;
static uint32_t modWork = 0;                      // cells re-checked last update (printed for comparison)

static void modFloodReset() { modReady = false; }

static void modFloodUpdate(int cx, int cy, bool toGoal) {
  if (!modReady || modToGoal != toGoal) {         // first step or new target: one full flood
    flood(toGoal); modReady = true; modToGoal = toGoal; modWork = (uint32_t)mazeW * mazeH; return;
  }
  static uint8_t sx[MAZE_MAX * MAZE_MAX * 4], sy[MAZE_MAX * MAZE_MAX * 4];
  const int CAP = MAZE_MAX * MAZE_MAX * 4;
  const uint16_t LIMIT = (uint16_t)(mazeW * mazeH);   // a distance this big means "can't get there"
  int top = 0; modWork = 0;
  sx[top] = cx; sy[top++] = cy;
  for (int d = 0; d < 4; d++) { int nx = cx + DX[d], ny = cy + DY[d]; if (inMaze(nx, ny)) { sx[top] = nx; sy[top++] = ny; } }
  while (top > 0) {
    int x = sx[--top], y = sy[top];
    if (++modWork > 50000) { flood(toGoal); return; }          // safety net
    if (isTarget(x, y, toGoal)) continue;
    uint16_t md = UNREACHABLE;
    for (int d = 0; d < 4; d++) if (edgeOpen(x, y, d, false)) md = min(md, floodDist[x + DX[d]][y + DY[d]]);
    uint16_t want = (md == UNREACHABLE || md + 1 > LIMIT) ? UNREACHABLE : md + 1;
    if (floodDist[x][y] != want) {
      floodDist[x][y] = want;
      for (int d = 0; d < 4; d++)
        if (edgeOpen(x, y, d, false) && top < CAP) { sx[top] = x + DX[d]; sy[top++] = y + DY[d]; }
    }
  }
}

// ---------------------------------------------------------------- weighted flood (turns cost extra)
constexpr uint16_t COST_CELL = 10, COST_TURN = 8, COST_UTURN = 25;
static uint16_t wCost[MAZE_MAX][MAZE_MAX][4];    // cost to the target from (x,y) when facing d

static inline uint16_t turnCost(int from, int to) {
  int t = (to - from + 4) & 3;
  return t == 0 ? 0 : (t == 2 ? COST_UTURN : COST_TURN);
}

static void weightedFlood(bool toGoal, bool knownOnly) {
  for (int x = 0; x < mazeW; x++) for (int y = 0; y < mazeH; y++) for (int h = 0; h < 4; h++)
    wCost[x][y][h] = isTarget(x, y, toGoal) ? 0 : UNREACHABLE;
  bool changed = true; int passes = 0;
  while (changed && passes++ < mazeW * mazeH) {            // Bellman-Ford style relaxing
    changed = false;
    for (int x = 0; x < mazeW; x++) for (int y = 0; y < mazeH; y++) {
      if (isTarget(x, y, toGoal)) continue;
      for (int h = 0; h < 4; h++) {
        uint16_t best = wCost[x][y][h];
        for (int d = 0; d < 4; d++) {
          if (!edgeOpen(x, y, d, knownOnly)) continue;
          uint16_t c = wCost[x + DX[d]][y + DY[d]][d];
          if (c == UNREACHABLE) continue;
          uint16_t total = c + COST_CELL + turnCost(h, d);
          if (total < best) best = total;
        }
        if (best < wCost[x][y][h]) { wCost[x][y][h] = best; changed = true; }
      }
    }
  }
  for (int x = 0; x < mazeW; x++) for (int y = 0; y < mazeH; y++) {     // numbers for the map view (in cells)
    uint16_t m = UNREACHABLE;
    for (int h = 0; h < 4; h++) m = min(m, wCost[x][y][h]);
    floodDist[x][y] = m == UNREACHABLE ? UNREACHABLE : (m + COST_CELL / 2) / COST_CELL;
  }
}

static int weightedBest(int x, int y, int h, bool knownOnly) {
  int best = -1; uint32_t bestC = 0xFFFFFFFF;
  for (int d = 0; d < 4; d++) {
    if (!edgeOpen(x, y, d, knownOnly)) continue;
    uint16_t c = wCost[x + DX[d]][y + DY[d]][d];
    if (c == UNREACHABLE) continue;
    uint32_t total = (uint32_t)c + COST_CELL + turnCost(h, d);
    if (total < bestC) { bestC = total; best = d; }
  }
  return best;
}

// ---------------------------------------------------------------- wall followers
static int wallFollow(bool leftHand) {
  const int order[4] = {leftHand ? (heading + 3) & 3 : (heading + 1) & 3, heading,
                        leftHand ? (heading + 1) & 3 : (heading + 3) & 3, (heading + 2) & 3};
  for (int k = 0; k < 4; k++) if (edgeOpen(cellX, cellY, order[k], false)) return order[k];
  return -1;
}

// ---------------------------------------------------------------- random explorer
// Counts how often each cell was visited. At every cell: look at the open ways, keep the ones that
// lead to the least-visited neighbour, and pick one of those at random. Going straight back is only
// allowed at a dead end. Visiting the least-used way first means it can never loop forever.
static uint8_t visits[MAZE_MAX][MAZE_MAX];
static bool randToGoal = true, randStarted = false;
static int randomExplore(bool toGoal) {
  if (!randStarted || toGoal != randToGoal) {
    memset(visits, 0, sizeof(visits)); randToGoal = toGoal; randStarted = true;
    randomSeed(micros() ^ (millis() << 8));
  }
  if (visits[cellX][cellY] < 255) visits[cellX][cellY]++;
  int pick[4], n = 0, best = 256;
  for (int pass = 0; pass < 2 && n == 0; pass++)
    for (int d = 0; d < 4; d++) {
      if (!edgeOpen(cellX, cellY, d, false)) continue;
      if (pass == 0 && d == ((heading + 2) & 3)) continue;     // no U-turn unless it is a dead end
      int v = visits[cellX + DX[d]][cellY + DY[d]];
      if (v < best) { best = v; n = 0; }
      if (v == best) pick[n++] = d;
    }
  if (n == 0) return -1;
  int d = pick[random(n)];
  Serial.printf("random: %d way(s) with %d visits -> %c\n", n, best, DIR_CH[d]);
  return d;
}

// ---------------------------------------------------------------- one decision during a search
// Returns the direction to drive next from the current cell, or -1 if the target can't be reached.
static int solverChoose(bool toGoal) {
  switch (searchAlgo) {
    case ALGO_MOD_FLOOD:
      modFloodUpdate(cellX, cellY, toGoal);
      return floodDist[cellX][cellY] == UNREACHABLE ? -1 : bestDir(cellX, cellY, heading);
    case ALGO_WEIGHTED:
      weightedFlood(toGoal, false);
      return weightedBest(cellX, cellY, heading, false);
    case ALGO_LEFT_HAND:
    case ALGO_RIGHT_HAND:
      flood(toGoal);                                   // only for the map view / getting home
      if (!toGoal) return floodDist[cellX][cellY] == UNREACHABLE ? -1 : bestDir(cellX, cellY, heading);
      return wallFollow(searchAlgo == ALGO_LEFT_HAND);
    case ALGO_RANDOM:
      flood(toGoal);                                   // map view + the trip home uses the flood
      if (!toGoal) return floodDist[cellX][cellY] == UNREACHABLE ? -1 : bestDir(cellX, cellY, heading);
      for (int i = 0; i < goalCount; i++)              // goal next door? just go in
        for (int d = 0; d < 4; d++)
          if (edgeOpen(cellX, cellY, d, false) && cellX + DX[d] == goalX[i] && cellY + DY[d] == goalY[i]) return d;
      return randomExplore(toGoal);
    default:
      flood(toGoal);
      return floodDist[cellX][cellY] == UNREACHABLE ? -1 : bestDir(cellX, cellY, heading);
  }
}

// ---------------------------------------------------------------- speed-run path
// Plans the route from the current cell to the goal through walls already seen open.
// Fills dirs[] (one direction per cell step) and returns the number of steps, or -1.
static int planPath(int* dirs, int maxSteps) {
  bool weighted = SPEED_RUN_WEIGHTED;
  if (weighted) weightedFlood(true, true); else flood(true, true);
  int n = 0, x = cellX, y = cellY, h = heading;
  while (!isGoal(x, y)) {
    if (n >= maxSteps) return -1;
    int d = -1;
    if (weighted) d = weightedBest(x, y, h, true);
    else {
      uint16_t best = UNREACHABLE;
      const int order[4] = {h, (h + 1) & 3, (h + 3) & 3, (h + 2) & 3};
      for (int k = 0; k < 4; k++) {
        int dd = order[k];
        if (!edgeOpen(x, y, dd, true)) continue;
        if (floodDist[x + DX[dd]][y + DY[dd]] < best) { best = floodDist[x + DX[dd]][y + DY[dd]]; d = dd; }
      }
    }
    if (d < 0) return -1;
    dirs[n++] = d; x += DX[d]; y += DY[d]; h = d;
  }
  return n;
}

static void selectAlgo(int a) {
  searchAlgo = ((a % ALGO_COUNT) + ALGO_COUNT) % ALGO_COUNT;
  modFloodReset(); randStarted = false;
  Serial.printf("Search algorithm: %d = %s\n", searchAlgo + 1, ALGO_NAME[searchAlgo]);
}

// ---------------------------------------------------------------- explore until the best route is proven
// After reaching the goal: compare the best route through walls we KNOW are open with the best route
// if every unseen wall were open. If they differ, a shorter route might exist, so return the cells
// that could be on it as targets (floodDist then points toward the nearest one).
static uint16_t dFromStart[MAZE_MAX][MAZE_MAX], dFromGoal[MAZE_MAX][MAZE_MAX];

static void floodToCells(const uint8_t mask[MAZE_MAX][MAZE_MAX]) {
  static uint8_t qx[MAZE_MAX * MAZE_MAX], qy[MAZE_MAX * MAZE_MAX];
  int head = 0, tail = 0;
  for (int x = 0; x < mazeW; x++) for (int y = 0; y < mazeH; y++) {
    floodDist[x][y] = mask[x][y] ? 0 : UNREACHABLE;
    if (mask[x][y]) { qx[tail] = x; qy[tail++] = y; }
  }
  while (head < tail) {
    int x = qx[head], y = qy[head++];
    for (int d = 0; d < 4; d++) {
      if (!edgeOpen(x, y, d, false)) continue;
      int nx = x + DX[d], ny = y + DY[d];
      if (floodDist[nx][ny] != UNREACHABLE) continue;
      floodDist[nx][ny] = floodDist[x][y] + 1; qx[tail] = nx; qy[tail++] = ny;
    }
  }
}

// returns 0 = best route proven (or nothing left worth checking), 1 = go check: floodDist leads to the targets
static int exploreStep(uint16_t* knownLen, uint16_t* bestLen, int* targets) {
  static uint8_t mask[MAZE_MAX][MAZE_MAX];
  flood(false);       memcpy(dFromStart, floodDist, sizeof floodDist);
  flood(true);        memcpy(dFromGoal, floodDist, sizeof floodDist);
  uint16_t opt = dFromGoal[startX][startY];
  flood(true, true);  uint16_t kn = floodDist[startX][startY];
  *knownLen = kn; *bestLen = opt; *targets = 0;
  if (kn == opt || opt == UNREACHABLE) return 0;
  memset(mask, 0, sizeof mask);
  for (int x = 0; x < mazeW; x++) for (int y = 0; y < mazeH; y++)
    if (dFromStart[x][y] != UNREACHABLE && dFromGoal[x][y] != UNREACHABLE &&
        dFromStart[x][y] + dFromGoal[x][y] == opt && (seenBits[x][y] & 0x0F) != 0x0F) { mask[x][y] = 1; (*targets)++; }
  if (*targets == 0) return 0;
  floodToCells(mask);
  return floodDist[cellX][cellY] == UNREACHABLE ? 0 : 1;
}
