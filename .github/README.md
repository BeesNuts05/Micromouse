# Micromouse

ONU IEEE Micromouse: maze simulator, firmware simulator, maze builder and sensor & motor test, all in one Windows app (the Micromouse Control Center).

## Get it

1. On github.com/BeesNuts05/Micromouse click **Code → Download ZIP**, then unzip it anywhere (for example to your Desktop).
2. Install **Python 3.10+** from [python.org](https://www.python.org/downloads/) and tick **"Add python.exe to PATH"**.
3. Double-click **Micromouse.bat**. The first time takes about 2 minutes: it builds the app, puts a **Micromouse** icon on your desktop, and opens it.

After that, use the desktop icon.

## On your phone

Open **https://beesnuts05.github.io/Micromouse/** - maze simulator, maze builder, sensor & motor test over Bluetooth, and the encoder calculator. Tap Share → *Add to Home Screen* to use it like an app. iPhone: Bluetooth needs the free **Bluefy** browser. Android: Chrome.

## Updates

Every time it opens, the app checks this repo and installs anything new by itself. Your own `settings*.h` files, sketches and mazes are kept.
To release an update, push to `main`.

## What's inside

- `Micromouse.bat` - the only thing you need to click (it hides `files` and `.github` the first time)
- `files/app` - the Control Center app
- `files/maze_simulator` - maze simulator, maze files, and the firmware simulator (runs the real `.ino` on a fake ESP32-S3)
- `files/maze_simulator/mazesim/firmware_sim/firmware/micromouse` - the maze firmware (flash this to the mouse)
- `files/sensor_test` - sensor & motor test window and its Arduino sketch
- `files/Micromouse PC Simulation & Testing Guide (START HERE).docx` - the full guide

Optional: the firmware simulator needs a C++ compiler ([w64devkit](https://github.com/skeeto/w64devkit/releases), unzipped to `C:\`).
On Windows 11 also turn **Smart App Control** off (Windows Security → App & browser control → Smart App Control settings → Off), or Windows blocks the simulator program it builds.
