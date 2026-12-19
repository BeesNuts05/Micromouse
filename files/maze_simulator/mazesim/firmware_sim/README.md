# Micromouse Firmware Simulator

This runs your **real Arduino code** for the mouse on the PC, using a fake ESP32-S3 that is wired exactly like the Micromouse schematic. The simulated mouse has the same pins, two DRV8833s, N20 100:1 motors, encoders counted ×4, 36 mm wheels, a TCA9548A multiplexer, six VL53L1X sensors, the S1–S8 buttons, the R/Y/G LEDs and the battery divider. It drives around the maze in `maze_sim.py` with real-scale physics.

The same `.ino` you test here is the one you flash to the real mouse.

## One-time setup (Windows)
1. **Install Python** from python.org. Tick **"Add python.exe to PATH"** during the install.
2. **Install a C++ compiler.** The simplest is **w64devkit**:
   - Go to https://github.com/skeeto/w64devkit/releases and download the x64 `.7z.exe` (or `.zip`).
   - Run or extract it to **`C:\`**, so that `C:\w64devkit\bin\g++.exe` exists.
   - That's all. The simulator finds it there on its own. MSYS2 and WinLibs work too.

On a Mac, run `xcode-select --install`. On Linux, install `g++`.

## Run it
1. Double-click **Run Simulator.bat**, or run `python maze_sim.py`.
2. Set **Input** to **Firmware sim** and click **Connect**. The first build takes 10–20 seconds.
3. Click **S1 go** on the Mouse board panel. The starter firmware searches its way to the goal using flood fill, then comes back to the start.
4. Click **S3 run** for a speed run along the best path it found. It drives smooth 90° arcs between cell edges instead of stopping to spin at each corner. That code is in `speedrun.h`. Set `USE_SMOOTH_TURNS 0` in `config.h` to go back to stop-and-turn.

**Screen**

| What you see | What it is |
|---|---|
| Solid blue mouse | Where the mouse really is (the physics) |
| Dashed white outline | Where the firmware *thinks* it is (its own odometry) |
| White walls and numbers | The firmware's own map: walls it has found and its flood-fill distances |
| Serial monitor | Everything the code prints, plus compile errors in red |
| `[sim] BUMP!` | The mouse hit a wall |

**Controls**

| Control | What it does |
|---|---|
| Serial box | Type something and press Send to give your code Serial input |
| Speed | Run the simulation from 0.25× to 10× |
| Pause | Freeze the simulation |
| Battery V | Test low-battery handling |
| Reset | Restart the ESP32 with the mouse back at the start. It recompiles if you changed the code |
| Edit maze | Editing walls while the mouse runs takes effect immediately. A new maze size restarts the firmware |

## Maze-solving algorithms (`solver.h`)
| # | Algorithm | What it does |
|---|---|---|
| 1 | Flood fill | Recalculates every cell's distance to the target at every step |
| 2 | Modified flood fill (default) | Only re-checks cells affected by newly found walls, so it does much less work per step |
| 3 | Weighted flood | Turns cost extra, so it prefers long straights |
| 4 | Left-hand wall follower | Keeps the left wall. Can't reach a goal that isn't connected to the outer wall |
| 5 | Right-hand wall follower | Same, keeping the right wall |

There are three ways to pick one:
- Set `SEARCH_ALGORITHM` in `config.h`.
- Press **S5** to step to the next one.
- Type **1–5** in Serial (`a` = next one).

The speed run uses the weighted route (fewest turns) when `SPEED_RUN_WEIGHTED` is 1.

## LEDs (`leds.h`)
| LED | Meaning |
|---|---|
| Yellow blinking N times, then a pause | Algorithm N is selected (idle) |
| Yellow solid | Search (slow) run |
| Green solid | Speed run |
| Green on while idle | Maze is mapped, so a speed run is ready |
| Yellow + green flashing together | Goal reached |
| Yellow + green flashing fast | Run stopped or failed |
| Red flashing | Battery getting low (below 7.0 V, `WARN_BATTERY_V`) |
| Red solid | Battery flat (below 6.6 V, `LOW_BATTERY_V`). Motors stop: turn the mouse off and charge it |

## Settings and calibration (one file per subsystem)
Every number you'd tune is in `firmware/micromouse/`, split by subsystem (each is a tab in the Arduino IDE):

| File | What's in it |
|---|---|
| `settings_maze.h` | Maze size, start, goal cells, run speeds, search algorithm, smooth turns, simulator maze |
| `settings_drive.h` | Wheel size, gear ratio, encoder PPR and x4 mode, track width, motor/encoder directions, driving gains, fan |
| `settings_sensors.h` | VL53L1X offsets, scales, positions, wall thresholds |
| `settings_power.h` | Battery warning levels |
| `settings.h` | Just includes the four files above |

- **Encoders:** type `e` in Serial, push the mouse exactly 1800 mm, type `e` again, then set `MM_PER_COUNT_MEASURED` = 1800 / counts.
- **Sensors:** type `d` to print corrected readings. Set `SENSOR_OFFSET_MM` (and `SENSOR_SCALE` if the error grows with distance). With the mouse centred in a cell, the `d` readings give `FRONT_STOP_MM_SET` and `SIDE_CENTER_MM_SET`.
- **Turns:** if 90° turns come out short, increase `TRACK_MM_SET`; if long, decrease it.

## Writing and testing your own code
- **Edit the sketch:** change `firmware/micromouse/` directly, or make a new sketch folder and point **Sketch:** at it with the `...` button.
- **Example test sketches:**
  - `firmware/sensor_check`: prints all six distances, the buttons and the battery.
  - `firmware/motor_test`: drives the wheels and prints encoder counts.
- **Libraries that work:** `Wire`, `VL53L1X` (Pololu), `ESP32Encoder` (Kevin Harrington), `WiFi`/`WiFiUdp`, and the core 3.x Arduino functions (`pinMode`, `digitalRead/Write`, `analogRead`, `analogReadMilliVolts`, `ledcAttach/ledcWrite`, `analogWrite`, `millis`, `micros`, `delay`, `Serial`).
- **Simulator-only functions:** `sim_api.h` lets the code read the maze size, start and goal you drew. Wrap those calls in `#ifdef MM_SIM`.

**Two rules the Arduino IDE hides from you:**
1. **Declare each function above the place you first use it,** or add a prototype line. The Arduino IDE adds prototypes for you; the simulator's compiler doesn't.
2. **Every waiting loop needs to call `millis()`, `delay()`, a sensor read, or something similar.** Simulated time only moves forward when your code calls the "hardware". A loop like `while (x) {}` that does pure math forever freezes the simulation, just like it would hang a real ESP32's watchdog.

**Not simulated yet:** Bluetooth (BLE), `attachInterrupt` (use ESP32Encoder for the encoders), and FreeRTOS tasks.

## Pin map (traced from schematic2_0)
| Function | GPIO |
|---|---|
| Left motor: DRV8833 AIN1 / AIN2 | 4 / 5 |
| Right motor: BIN1 / BIN2 | 6 / 7 |
| Fan: fan driver AIN1 | 15 |
| Left encoder A / B | 16 / 17 |
| Right encoder A / B | 18 / 8 |
| I2C SDA / SCL (TCA9548A at 0x70) | 13 / 14 |
| Multiplexer channels 0–5 | front, left, right, left 45, right 45, rear |
| Buttons S1–S8 (to GND) | 1, 42, 41, 40, 12, 47, 21, 39 |
| LEDs red / yellow / green | 11 / 10 / 9 |
| Battery divider (100k / 47k) | 2 |

If the code uses a wrong pin, the simulated hardware doesn't respond, the same as the real board. The simulator prints a `[sim]` warning when that happens.

## Things worth checking on the real board
- **Buttons have no pull-up resistors.** Use `INPUT_PULLUP`. With plain `INPUT` they read random values, and the simulator copies that behaviour.
- **DRV8833 nSLEEP pins aren't wired to anything.** That's fine on Pololu DRV8833 carrier boards, which pull nSLEEP high on the board. On a bare chip the motors would never wake up.
- **The fan driver's AIN2 isn't connected,** so the fan can only spin one way. That's fine for suction.
- **Encoder resolution is assumed** to be 7 pulses per motor turn per channel, giving 2800 counts per wheel turn at ×4. Your design slide said 1400 counts per turn at ×4, so measure it with `motor_test`. Then set `ENCODER_PPR` in `firmware/micromouse/config.h`, and `ENCODER_PPR` in `sim/src/wiring.h` too.
- **Motor and encoder directions** assume mirror-image mounting: the right side runs backwards compared with the left. If the real mouse differs, flip the `*_REVERSED` settings in `config.h` and the `RIGHT_*_MIRRORED` settings in `sim/src/wiring.h`.
- **Sensor positions, track width and body size** for the simulated mouse are in `sim/src/wiring.h`.

## Flashing the real mouse (Arduino IDE)
1. **Install the board package:** in **Boards Manager**, install **esp32 by Espressif**, version 3.x.
2. **Install the libraries:** in **Library Manager**, install **VL53L1X by Pololu** and **ESP32Encoder by Kevin Harrington**.
3. **Set up the board:** choose **ESP32S3 Dev Module**, and set **USB CDC On Boot: Enabled** so `Serial` works over USB.
4. **Upload:** open `firmware/micromouse/micromouse.ino` and upload it.
5. **Watch it live:** join the mouse's WiFi network "Micromouse" and use **Input: WiFi UDP** in the simulator.
