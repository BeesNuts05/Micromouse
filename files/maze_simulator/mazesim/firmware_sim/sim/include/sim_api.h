// Extra functions that only exist in the simulator (wrap uses in #ifdef MM_SIM).
// They let the firmware learn the maze size, start and goal you set in the simulator window,
// the same information you would type into config.h before a real run.
#pragma once
#ifdef MM_SIM
int  simMazeWidth();
int  simMazeHeight();
void simStart(int* x, int* y, int* dir);   // dir: 0 = N, 1 = E, 2 = S, 3 = W
int  simGoalCount();
void simGoal(int i, int* x, int* y);
#endif
