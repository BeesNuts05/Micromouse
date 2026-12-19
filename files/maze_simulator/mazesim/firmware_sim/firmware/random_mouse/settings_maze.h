// =====================================================================
//  MAZE + RUN SETTINGS
//  Maze size, start, goal cells, run speeds, search algorithm. Change before a run.
//  Part of settings.h - the other subsystems have their own settings_*.h tab.
// =====================================================================
#pragma once

// ---------- maze size (cells) ----------
#define MAZE_W  16            // columns (x)
#define MAZE_H  16           // rows (y)

// ---------- starting location ----------
// (0,0) is the bottom-left cell. x goes right, y goes up.
#define START_X    0
#define START_Y    0
#define START_DIR  0         // which way the mouse faces: 0 = N, 1 = E, 2 = S, 3 = W

// ---------- goal cell(s) ----------
// one {x, y} per goal cell, e.g. { {7,7}, {7,8}, {8,7}, {8,8} } for a 16x16 centre
#define GOAL_CELLS  { {7,7}, {7,8}, {8,7}, {8,8} }

// ---------- speeds (mm/s) ----------
#define SLOW_RUN_SPEED   100.0f    // search run: exploring the maze, stops at every cell
#define SPEED_RUN_SPEED  400.0f    // speed run: top speed on straights

// ---------- search algorithm ----------
// 0 = flood fill   1 = modified flood fill   2 = weighted flood (fewer turns)
// 3 = left-hand wall follower   4 = right-hand wall follower   5 = random explorer
// (S5 or Serial 1-6 changes it while running)
#define SEARCH_ALGORITHM       5
#define SPEED_RUN_WEIGHTED     1        // speed-run route: 1 = fewest turns, 0 = fewest cells
#define USE_SMOOTH_TURNS       1        // speed run: 1 = curved 90s, 0 = stop and spin
#define EXPLORE_FOR_BEST_ROUTE 1        // after the goal, keep exploring until the shortest route is proven
#define EXPLORE_MAX_STEPS      300      // give up that extra exploring after this many cells
#define LOOKAHEAD_MAPPING      1        // learn far-away walls from the 45s / long readings

// ---------- simulator only ----------
// 1 = the simulator uses the maze, start and goal you draw in its window (ignores the values above)
// 0 = the simulator uses the values above (draw a maze of the same size in the window)
#define SIM_USE_WINDOW_MAZE  1
