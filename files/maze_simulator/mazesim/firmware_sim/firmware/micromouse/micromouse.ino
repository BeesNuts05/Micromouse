// =====================================================================
//  Micromouse - starter firmware (ESP32-S3-WROOM-1)
//
//  S1 = search: flood-fill to the goal, then back to the start (learns the maze)
//  S2 = stop
//  S3 = speed run along the best known path
//  S4 = forget the map
//  S5 = next search algorithm (flood fill, modified flood fill, weighted, left/right wall follower)
//  LEDs: yellow blinks N = algorithm N selected, yellow solid = search run, green solid = speed run,
//        green on while idle = maze mapped, red flashing = battery low, red solid = turn it off
//  Serial (115200): s = search, r = speed run, c = clear map, p = print map, b = battery,
//                   1-5 = pick search algorithm, a = next algorithm
//
//  Same code runs on the real mouse (Arduino IDE) and in the Micromouse simulator.
// =====================================================================
#include "settings.h"   // <-- maze size, start, goal, run speeds
#include "config.h"
#include "hardware.h"
#include "maze.h"
#include "motion.h"
#include "telemetry.h"
#include "speedrun.h"
#include "solver.h"
#include "lookahead.h"
#ifdef MM_SIM
#include "sim_api.h"
#endif

static bool mapExplored = false;

// Maze size, start and goal come from settings.h.
static void loadMazeSetup() {
  static const int goals[][2] = GOAL_CELLS;
  mazeW = MAZE_W; mazeH = MAZE_H;
  startX = START_X; startY = START_Y; startDir = START_DIR;
  goalCount = 0;
  for (auto& g : goals) if (goalCount < 16) { goalX[goalCount] = g[0]; goalY[goalCount++] = g[1]; }
#if defined(MM_SIM) && SIM_USE_WINDOW_MAZE
  mazeW = simMazeWidth(); mazeH = simMazeHeight();
  simStart(&startX, &startY, &startDir);
  goalCount = min(simGoalCount(), 16);
  for (int i = 0; i < goalCount; i++) simGoal(i, &goalX[i], &goalY[i]);
#endif
  mapClear();
}

// Maze setup sent by the phone's Maze Tracker: "setup 16 16 0 0 0 7,7;7,8;8,7;8,8"
// (size, start cell, start direction 0 N 1 E 2 S 3 W, goal cells). Replaces settings_maze.h until reset.
static void placeAtStart();
static bool applyPhoneSetup(const char* line) {
  int w, h, sx, sy, sd, used = 0;
  if (sscanf(line, "setup %d %d %d %d %d %n", &w, &h, &sx, &sy, &sd, &used) < 5) return false;
  if (w < 2 || h < 2 || w > MAZE_MAX || h > MAZE_MAX || sx < 0 || sy < 0 || sx >= w || sy >= h || sd < 0 || sd > 3) {
    teleMsg("Maze setup refused: size 2-32, start inside the maze"); return false; }
  int gx[16], gy[16], gc = 0;
  const char* p = line + used;
  while (*p && gc < 16) {
    int x, y, k = 0;
    if (sscanf(p, "%d,%d%n", &x, &y, &k) != 2) break;
    if (x >= 0 && y >= 0 && x < w && y < h) { gx[gc] = x; gy[gc++] = y; }
    p += k; while (*p == ';' || *p == ' ') p++;
  }
  if (!gc) { teleMsg("Maze setup refused: pick at least one goal cell"); return false; }
  mazeW = w; mazeH = h; startX = sx; startY = sy; startDir = sd; goalCount = gc;
  for (int i = 0; i < gc; i++) { goalX[i] = gx[i]; goalY[i] = gy[i]; }
  mapClear(); mapExplored = false; ledMapReady = false; modFloodReset();
  placeAtStart(); flood(true);
  char m[120];
  snprintf(m, sizeof m, "Maze set from the phone: %dx%d, start (%d,%d) facing %c, %d goal cell(s). Put the mouse at the start and press S1.",
           w, h, sx, sy, DIR_CH[sd], gc);
  Serial.println(m); teleMsg(m); sendMap();
  return true;
}

static void placeAtStart() {
  cellX = startX; cellY = startY; heading = startDir;
  poseX = (cellX + 0.5f) * CELL_MM; poseY = (cellY + 0.5f) * CELL_MM; poseTh = heading * HALF_PI;
  resetControl();
}

// Look at the walls around the current cell and remember them.
static void senseWalls() {
  waitMs(60);                                     // let every sensor take a fresh reading
  int far = lookaheadMap();                       // walls further away, from where the beams reach
  if (far) Serial.printf("           lookahead: learned %d edge(s) from the 45/long-range readings\n", far);
  bool f = dist[S_FRONT] < FRONT_WALL_MM;
  bool l = dist[S_LEFT] < SIDE_WALL_MM;
  bool r = dist[S_RIGHT] < SIDE_WALL_MM;
  bool b = dist[S_REAR] < FRONT_WALL_MM;
  setWall(cellX, cellY, heading, f);
  setWall(cellX, cellY, (heading + 3) & 3, l);
  setWall(cellX, cellY, (heading + 1) & 3, r);
  setWall(cellX, cellY, (heading + 2) & 3, b);
}

static void printMap() {
  Serial.printf("Map %dx%d (numbers = flood distance to goal)\n", mazeW, mazeH);
  flood(true);
  for (int y = mazeH - 1; y >= 0; y--) {
    for (int x = 0; x < mazeW; x++) Serial.print(hasWall(x, y, 0) ? "+---" : "+   ");
    Serial.println("+");
    for (int x = 0; x < mazeW; x++) {
      Serial.print(hasWall(x, y, 3) ? "|" : " ");
      if (x == cellX && y == cellY) Serial.printf(" %c ", "^>v<"[heading]);
      else if (floodDist[x][y] == UNREACHABLE) Serial.print(" ? ");
      else Serial.printf("%3d", floodDist[x][y] > 999 ? 999 : floodDist[x][y]);
    }
    Serial.println(hasWall(mazeW - 1, y, 1) ? "|" : " ");
  }
  for (int x = 0; x < mazeW; x++) Serial.print("+---");
  Serial.println("+");
}

// Turn to direction d and drive one cell, ending centred in the next cell.
static bool driveOneCell(int d) {
  if (!turnTo(d)) return false;
  alignToFrontWall();
  if (!moveStraight(CELL_MM, SEARCH_SPEED_MMS)) return false;
  stopAndSettle();
  cellX += DX[heading]; cellY += DY[heading];
  alignToFrontWall();
  poseX = (cellX + 0.5f) * CELL_MM; poseY = (cellY + 0.5f) * CELL_MM;   // trust the maze grid
  return true;
}

// Explore cell by cell toward the goal (or back to the start) using flood fill.
static bool searchTo(bool toGoal) {
  int steps = 0;
  while (!abortRun) {
    senseWalls();
    bool arrived = toGoal ? isGoal(cellX, cellY) : (cellX == startX && cellY == startY);
    if (arrived) return true;
    uint32_t tc = micros();
    int d = solverChoose(toGoal);
    tc = micros() - tc;
    if (d < 0) { Serial.println("No way to the target - is the maze closed off?"); return false; }
    Serial.printf("[%6.2fs] (%d,%d) facing %c  walls F%d L%d R%d  %d to go -> %c", millis() / 1000.0f, cellX, cellY,
                  DIR_CH[heading], hasWall(cellX, cellY, heading), hasWall(cellX, cellY, (heading + 3) & 3),
                  hasWall(cellX, cellY, (heading + 1) & 3), floodDist[cellX][cellY], DIR_CH[d]);
    if (searchAlgo == ALGO_MOD_FLOOD) Serial.printf("  (re-checked %lu cells)", (unsigned long)modWork);
    Serial.println();
    sendMap();
    if (!driveOneCell(d)) return false;
    if (++steps > mazeW * mazeH * 4) { Serial.println("Giving up - too many steps (wall followers can't reach a goal on an 'island')"); return false; }
  }
  return false;
}

// After the goal: visit cells that could still be on a shorter route until the best one is proven.
static bool exploreForBest() {
  int steps = 0;
  while (!abortRun) {
    senseWalls();
    uint16_t kn, best; int targets;
    if (exploreStep(&kn, &best, &targets) == 0) {
      Serial.printf("Best route proven: %d cells%s\n", kn == UNREACHABLE ? best : kn, steps ? "" : " (already known)");
      sendMap(); return true;
    }
    int d = bestDir(cellX, cellY, heading);
    if (d < 0) return true;
    Serial.printf("[%6.2fs] (%d,%d) best known route %d cells, could be %d: checking %d unexplored cell(s) -> %c\n",
                  millis() / 1000.0f, cellX, cellY, kn, best, targets, DIR_CH[d]);
    sendMap();
    if (!driveOneCell(d)) return false;
    if (++steps >= EXPLORE_MAX_STEPS) { Serial.println("Exploration step limit reached - heading home"); return true; }
  }
  return false;
}

static void finishRun(const char* what, bool ok, uint32_t t0) {
  stopAndSettle(); setFan(0);
  Serial.printf("%s %s in %.1f s\n", what, ok ? "finished" : battDead ? "stopped (battery flat)" : stalled ? "stopped (stuck on a wall)" : abortRun ? "stopped (S2)" : "failed",
                (millis() - t0) / 1000.0f);
  if (!ok && !battDead) { setLedMode(LED_FAIL); waitMs(1000); }
  setLedMode(LED_IDLE);
  sendMap();
  abortRun = stalled = false;
  while (buttonDown(2)) waitMs(10);
}

static void runSearch() {
  Serial.println("\n=== SEARCH RUN ===");
  Serial.printf("Algorithm: %s\n", ALGO_NAME[searchAlgo]);
  modFloodReset();
  abortRun = stalled = false; setLedMode(LED_SEARCH); waitMs(800);   // hands off the mouse
  uint32_t t0 = millis(); setFan(FAN_DUTY);
  bool ok = searchTo(true);
  if (ok) { Serial.printf("Reached the goal at (%d,%d) in %.1f s - heading back\n", cellX, cellY, (millis() - t0) / 1000.0f);
            setLedMode(LED_GOAL); sendMap(); waitMs(900); setLedMode(LED_SEARCH);
#if EXPLORE_FOR_BEST_ROUTE
            ok = exploreForBest();
            if (ok) Serial.println("Heading home");
#endif
            if (ok) ok = searchTo(false); }
  if (ok) { turnTo(startDir); mapExplored = true; ledMapReady = true; }
  finishRun("Search", ok, t0);
}

static void runFast() {
  Serial.println("\n=== SPEED RUN ===");
  static int dirs[MAZE_MAX * MAZE_MAX];
  int n = planPath(dirs, MAZE_MAX * MAZE_MAX);
  if (n < 0) { Serial.println("No known path yet - do a search run (S1) first"); return; }
  Serial.printf("Route: %d cells (%s)\n", n, SPEED_RUN_WEIGHTED ? "weighted: fewest turns" : "shortest");
  abortRun = stalled = false; setLedMode(LED_SPEED); waitMs(800);
  uint32_t t0 = millis(); setFan(FAN_DUTY);
  bool ok = n > 0;
  int gx = cellX, gy = cellY;
  for (int i = 0; i < n; i++) { gx += DX[dirs[i]]; gy += DY[dirs[i]]; }
#if USE_SMOOTH_TURNS
  if (ok) {
    int m = buildSegments(dirs, n);
    Serial.printf("Path: %d segments:", m);
    for (int k = 0; k < m; k++) {
      if (segs[k].arc) Serial.print(segs[k].turn > 0 ? " R" : " L");
      else Serial.printf(" %.0f", segs[k].len);
    }
    Serial.println();
    ok = turnTo(dirs[0]) && driveSegments(m);
    if (ok) { cellX = gx; cellY = gy; alignToFrontWall();
              poseX = (cellX + 0.5f) * CELL_MM; poseY = (cellY + 0.5f) * CELL_MM; }
  }
#else
  for (int i = 0; ok && i < n && !abortRun; ) {         // stop-and-turn: one move per straight
    int d = dirs[i], run = 1;
    while (i + run < n && dirs[i + run] == d) run++;
    Serial.printf("[%6.2fs] (%d,%d) -> %c x%d\n", millis() / 1000.0f, cellX, cellY, DIR_CH[d], run);
    ok = turnTo(d) && moveStraight(run * CELL_MM, RUN_SPEED_MMS);
    stopAndSettle();
    if (!ok) break;
    cellX += DX[d] * run; cellY += DY[d] * run; i += run;
    alignToFrontWall();
    poseX = (cellX + 0.5f) * CELL_MM; poseY = (cellY + 0.5f) * CELL_MM;
  }
#endif
  if (ok && isGoal(cellX, cellY)) { setLedMode(LED_GOAL); waitMs(900); }
  finishRun("Speed run", ok && isGoal(cellX, cellY), t0);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nMicromouse starting");
  ioInit();
  motorsInit();
  encodersInit();
  int n = sensorsInit();
  Serial.printf("%d of 6 distance sensors found\n", n);
  telemetryInit();
  loadMazeSetup();
  placeAtStart();
  flood(true);                                    // so the map shows real distances before the first run
  lastVolts = battFiltered = batteryVolts();
  Serial.printf("Battery %.2f V\n", lastVolts);
  Serial.printf("Maze %dx%d, start (%d,%d) facing %c, %d goal cell(s)\n", mazeW, mazeH, startX, startY, DIR_CH[startDir], goalCount);
  Serial.printf("Search algorithm: %d = %s (S5 or Serial 1-5 to change)\n", searchAlgo + 1, ALGO_NAME[searchAlgo]);
  Serial.println("Ready: press S1 to search, S3 for a speed run");
}

void loop() {
  controlTick();
  ledBlinkCount = searchAlgo + 1;

  static bool warned = false;
  if (battWarn && !warned) { warned = true; Serial.printf("Battery getting low: %.2f V\n", battFiltered); }
  if (!battWarn) warned = false;
  if (battDead) {                                   // solid red: everything off until you swap/charge the battery
    setMotors(0, 0); setFan(0);
    Serial.printf("BATTERY FLAT %.2f V - turn the mouse off and charge it\n", battFiltered);
    while (battDead) waitMs(50);
    Serial.println("Battery OK again");
  }

  static char phoneLine[200];
  if (teleTakeLine(phoneLine, sizeof phoneLine)) {                // the phone's Maze Tracker sent its setup
    if (!applyPhoneSetup(phoneLine)) Serial.printf("Phone sent: %s\n", phoneLine);
  }

  int cmd = Serial.available() ? Serial.read() : -1;
  if (buttonDown(1) || cmd == 's') { while (buttonDown(1)) waitMs(10); runSearch(); }
  else if (buttonDown(3) || cmd == 'r') { while (buttonDown(3)) waitMs(10); runFast(); }
  else if (buttonDown(4) || cmd == 'c') { while (buttonDown(4)) waitMs(10); mapClear(); mapExplored = false; ledMapReady = false; modFloodReset();
                                          Serial.println("Map cleared"); sendMap(); }
  else if (buttonDown(5) || cmd == 'a') { while (buttonDown(5)) waitMs(10); selectAlgo(searchAlgo + 1); }
  else if (cmd >= '1' && cmd <= '5') selectAlgo(cmd - '1');
  else if (cmd == 'p') printMap();
  else if (cmd == 'b') Serial.printf("Battery %.2f V\n", batteryVolts());
  else if (cmd == 'e') {                          // encoder calibration: counts since the last 'e'
    static long zl = 0, zr = 0;
    long l = encLeft() - zl, r = encRight() - zr;
    Serial.printf("Encoders since last 'e':  L %ld  R %ld counts  (avg %.1f mm at %.5f mm/count)  - now zeroed\n",
                  l, r, (l + r) * 0.5f * MM_PER_COUNT, MM_PER_COUNT);
    zl = encLeft(); zr = encRight();
  }
  else if (cmd == 'd') {                          // sensor check (corrected readings, mm)
    waitMs(100);
    Serial.printf("Sensors (mm): front %d  left %d  right %d  left45 %d  right45 %d  rear %d\n",
                  dist[S_FRONT], dist[S_LEFT], dist[S_RIGHT], dist[S_LEFT45], dist[S_RIGHT45], dist[S_REAR]);
  }
}
