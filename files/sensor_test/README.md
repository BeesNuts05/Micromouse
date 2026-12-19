# Micromouse Sensor + Motor Test

A PC window that shows the mouse from above with all six distance sensors, plus both wheel speeds and encoder counts, live over Bluetooth. It has buttons to test the motors and the fan. Everything is in **mm**.

## Files
- `Run Sensor Test.bat`: double-click to start. On the first run it installs `bleak` (Bluetooth) and `pyserial` (USB).
- `sensor_test.py`: the window.
- `micromouse_sensor_test/micromouse_sensor_test.ino`: upload this to the mouse.
- `micromouse_sensor_test/settings_*.h`: **all settings, one file per subsystem**, each a tab in the Arduino IDE:
  - `settings_sensors.h`: VL53L1X calibration, wall thresholds, sensor mode/timing, sensor positions
  - `settings_drive.h`: wheel size, encoder PPR, motor and encoder directions, motor-test limits
  - `settings_power.h`: battery warning level
  - `settings_comms.h`: Bluetooth name, update rate
  - `settings.h` just includes the four files above.
  The mouse sends these values to the window, which lists them in its "settings.h" box.
- The full step-by-step guide is `Micromouse PC Simulation & Testing Guide (START HERE).docx` in the MM Python folder; the Micromouse Control Center app shows the same steps.

## On the mouse (Arduino IDE)
1. Set the board to **ESP32S3 Dev Module** (Arduino-ESP32 core 4.x or 3.x).
2. Under Tools, set Partition Scheme to **Huge APP (3MB No OTA)**, and set USB CDC On Boot to **Enabled** if you plug into the board's native USB port.
3. Install the library **VL53L1X by Pololu**. Bluetooth and the encoder counter (PCNT) are built into the core, so nothing else is needed.
4. Upload `micromouse_sensor_test.ino`. The mouse advertises as **Micromouse**, and the green LED turns on once the PC connects.

The ESP32-S3 has Bluetooth Low Energy only, so don't pair it in Windows. The app finds it by name.

## In the window
- **Source:**
  - **Bluetooth (BLE)** or **USB Serial:** the real mouse.
  - **Simulated:** a fake mouse, no hardware.
  - **Firmware sim:** runs the real sketch on the PC. It needs the maze_simulator folder next to this one.
- **Left:** the mouse from above. Green beam = wall, blue = open.
- **Middle:**
  - Sensor readings (raw, calibrated mm, average, noise ±, status, wall).
  - Wheel speeds in mm/s with encoder counts and duty.
  - Motor test: Forward / Back / Spin left / Spin right at the chosen duty %, **STOP**, fan on/off, and zero encoders. Lift the wheels first.
  - Battery and buttons.
- **Right:** the settings.h values the mouse is running, the log, and a command box.

Motor tests stop by themselves after `MOTOR_TEST_MAX_MS` (5 s). They also stop on STOP, on S2, or if the PC disconnects.

## Calibrating (settings_sensors.h / settings_drive.h, mm)
```c
const int   SENSOR_OFFSET_MM[6] = {    0,    0,    0,    0,    0,    0 };
const float SENSOR_SCALE[6]     = { 1.00, 1.00, 1.00, 1.00, 1.00, 1.00 };
```
The order is front, left, right, left45, right45, rear, and mm = raw × scale + offset.
1. Hold a wall a known distance (e.g. 100 mm) from a sensor's face.
2. Read the sensor's **Raw** value.
3. Set offset = known − raw. Upload again.

Shortcut: type `cal 100` in the command box with a wall 100 mm from the sensors. It prints the offset line to paste in.

These are the same names as in the maze firmware's `settings_sensors.h` and `settings_drive.h`, so copy them straight over.

If a wheel spins the wrong way on **Forward**, flip `LEFT/RIGHT_MOTOR_REVERSED`. If a speed shows negative going forward, flip `LEFT/RIGHT_ENCODER_REVERSED`.

## Commands (command box or Arduino Serial Monitor)
| Command | What it does |
|---|---|
| `motor 30 30` | Drive the wheels, -100 to 100 % |
| `fan 50` | Run the fan, 0 to 100 % |
| `stop` | Motors and fan off |
| `zero` | Encoder counts back to 0 |
| `cal 100` | Calibrate offsets against a wall 100 mm away |
| `info` | Print the current setup |
| `rate 50` / `mode S` / `budget 20` | Sensor timing, until the next reset |

## Pins (from PRB2_electronics_Diagram.sch)
| Function | Pins |
|---|---|
| I2C SDA / SCL | 13 / 14, to the TCA9548A at 0x70 |
| Mux channels | 0 front, 1 left, 2 right, 3 left45, 4 right45, 5 rear |
| Motors (DRV8833) | left 4/5, right 6/7, fan 15 |
| Encoders | left 16/17, right 18/8 |
| LEDs green / yellow / red | 9 / 10 / 11 |
| Battery divider | GPIO 2 |
| Buttons S1–S8 | 1, 42, 41, 40, 12, 47, 21, 39 |

**Turn test** – window buttons ↺ 90° left / 90° right ↻ / 180° / 360° (or type `turn 90 30` = degrees, duty %).
Put the mouse on the floor. It spins by encoder counts using `TRACK_MM`, then prints the angle the encoders measured.
If the real turn is short, make `TRACK_MM` bigger; if long, smaller. Overshoot → raise `TURN_COAST_S` (both in `settings_drive.h`).
