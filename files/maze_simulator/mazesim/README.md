# Micromouse Maze Simulator

> **New: Firmware sim.** Run the mouse's actual Arduino code on the PC against a simulated ESP32-S3 wired like your schematic. Starter firmware with flood fill is included. See **firmware_sim/README.md**.

This app shows your mouse live in a maze, using data from the ESP32. It also has a dashboard for motor speeds and all six wall sensors, and a maze editor for any size of maze.

## Run it
Python 3.9+ on Windows or Mac:
```
python maze_sim.py                          # opens a random 16x16
python maze_sim.py mazes/example_16x16.json
```
Extras, only needed for the input you use:
```
pip install bleak       # Bluetooth (BLE)
pip install pyserial    # USB Serial
```
To try it without the mouse, choose **Input: Demo** and click **Connect**. A fake mouse will follow the left-hand wall through the maze.

## Inputs
| Input | ESP32 side | Simulator setting |
|---|---|---|
| Bluetooth (BLE) | `esp32_telemetry_ble/esp32_telemetry_ble.ino` | BLE name `Micromouse` |
| WiFi UDP | `esp32_telemetry/esp32_telemetry.ino` (the ESP32 makes a `Micromouse` WiFi network: join it from the laptop) | Port `4210` |
| WiFi TCP | any telnet-style "WiFi serial" server on the ESP32 | ESP32 IP and port |
| USB Serial | `Serial.print` the same line | COM port and baud rate |
| **Firmware sim** | No mouse needed. Your Arduino code runs on a simulated ESP32-S3 wired like the schematic | See `firmware_sim/README.md` |

The ESP32-S3 only has **BLE**, not classic Bluetooth, so `BluetoothSerial` won't work on it. Use the BLE sketch instead. If Windows Firewall asks about Python on WiFi UDP, allow it.

## What the ESP32 sends
Send one line per update, about 20 per second:
```
{"x":3,"y":5,"h":90,"ml":312,"mr":309,"fan":75,"front":120,"left45":85,"right45":90,"left":42,"right":44,"rear":1500}
```
- **`x`, `y`:** position in cells, counted from the bottom-left cell (0,0). A whole number means the centre of that cell, and fractions are fine while the mouse is moving. You can send `xmm`/`ymm` instead, measured in mm from the maze's outer corner.
- **`h`:** heading in degrees. 0 = north (up the maze), 90 = east. You can send `"dir":"N"` instead.
- **`ml`, `mr`, `fan`:** speeds in any unit you like. The bars scale automatically.
- **Sensors:** `front left45 right45 left right rear`, in mm. Short names also work (`f l r l45 r45 b`).
- **Other formats:** you can also send a plain CSV line in this order: `x,y,h,ml,mr,fan,front,left,right,left45,right45,rear`, or a `key=value` list.

The position is taken to be the **wheel-axle centre**. The mouse is drawn at its real size (90.16 × 118.84 mm, with the axle 69.6 mm behind the nose), and each sensor ray starts where that sensor sits on the body. To change any of these, edit the `BOT_*` and `SENSORS` lines at the top of `maze_sim.py`.

## Maze editor
Tick **Edit maze**, then pick a tool:
- **Walls:** click an edge to turn it on or off. **Red = wall, green dashed = open.** Click and drag to paint a whole row.
- **Start cell:** click a cell to make it the start. Use **Start faces** to set which way the mouse points.
- **Goal cells:** click cells to turn them on or off as goal cells. You can have as many as you like.

Use **New maze** to make any size: border only, every wall on, or a random solvable maze. **Save** and **Open** work with `.json` or the classic ASCII `.txt` format, so you can load competition mazes as text, with `S` and `G` marking the start and goal cells.

## Other features
- **Record CSV:** logs every message so you can replay or graph a run.
- **Visited cells:** cells the mouse has been in are shaded.
- **Reset:** puts the mouse back at the start and clears the trail, shading and graphs. In Demo it restarts the demo mouse.
- **Clear trail:** clears only the trail and the shading.
