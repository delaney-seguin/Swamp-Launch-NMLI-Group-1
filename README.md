# NMLI Avionics — Flight Data Logger

Flight computer for the Swamp Launch **New Member Launch Initiative (NMLI)** L1 rocket.
It sits in the avionics bay, notices the launch by itself, records altitude and
motion through the whole flight, and saves it. After recovery you plug it into a
laptop and one command downloads the flight and draws the graphs.

It only records. It doesn't fire anything; recovery is by motor ejection.

![Example plot from a bench shake test](data/flight_005.png)
*Example output from a bench shake test, not a real flight. A real flight shows
a climb to apogee and a slow descent under the parachute.*

---

## Contents

1. [What you need](#1-what-you-need)
2. [One-time laptop setup (about 15 minutes)](#2-one-time-laptop-setup-about-15-minutes)
3. [Before launch day](#3-before-launch-day)
4. [At the pad](#4-at-the-pad)
5. [After the flight: getting the data out](#5-after-the-flight-getting-the-data-out)
6. [Understanding the results](#6-understanding-the-results)
7. [Troubleshooting](#7-troubleshooting)
8. [For developers](#8-for-developers)

---

## 1. What you need

- A **laptop** (Windows or Mac).
- A **USB-C cable that carries data**. Some cables only charge. If the
  laptop never sees the board, try a different cable first.
- **This code** on the laptop (next section).

---

## 2. One-time laptop setup (about 15 minutes)

You only do this once per laptop.

### 2a. Download the code

1. At the top of this GitHub page, click the green **Code** button, then
   **Download ZIP**.
2. Unzip it somewhere easy to find, such as your Desktop. You'll get a folder
   called **NMLI-main**.

### 2b. Install Python

1. Go to **https://www.python.org/downloads/** and download the latest version.
2. Run the installer.
   - **Windows:** on the first screen, tick **"Add python.exe to PATH"**,
     then click **Install Now**.
   - **Mac:** click through the installer normally.

### 2c. Open a terminal in the NMLI-main folder

A terminal is a window where you type commands. Every command in this guide is
typed into a terminal that's "inside" the NMLI-main folder.

- **Windows 11:** open the NMLI-main folder in File Explorer, right-click an
  empty spot, and choose **Open in Terminal**.
- **Windows 10:** open the NMLI-main folder, click the address bar at the top,
  type `powershell`, and press Enter.
- **Mac:** open Terminal, type `cd ` (with a space after it), drag the NMLI-main
  folder into the Terminal window, and press Enter.

### 2d. Install the three add-ons the program needs

Copy this into the terminal and press Enter:

| Windows | Mac |
|---|---|
| `py -m pip install -r tools/requirements.txt` | `python3 -m pip install -r tools/requirements.txt` |

Wait for it to finish. Setup is done.

> **Windows vs Mac:** in the rest of this guide, Windows uses `py` and Mac
> uses `python3`. Wherever you see `py`, Mac users type `python3`.

---

## 3. Before launch day

### Charge the battery

Plug the board into any USB port, with the battery connected and the power
switch **ON**. A small **red light next to the USB plug** tells you how charging
is going:

- **Solid red:** charging.
- **Off:** full. From flat, this takes about an hour and a half.
- **Flickering:** the board can't see the battery. Check the battery plug.

### Find the board's port name

Each time you plug the board in, the laptop gives it a **port name**. Every
command needs it.

- **Windows:** right-click the Start button, open **Device Manager**, and
  expand **Ports (COM & LPT)**. Look for **USB Serial Device (COM8)** or
  **USB JTAG/serial debug unit (COM8)**. The **COM8** part is the port name;
  yours may be a different number. Unplug the board and see which entry
  disappears if you're not sure.
- **Mac:** in the terminal, type `ls /dev/cu.usbmodem*` and press Enter. The
  result (for example `/dev/cu.usbmodem1101`) is the port name.

The examples below use `COM8`. Type your own port name instead.

### Check the board is healthy

```
py tools/download_flight.py COM8 --status
```

You should see all three sensors listed as **OK**:

```
# sensors: BMP581 OK, IMU OK (0x6A), BMP388 OK (0x77)
```

If one says *not found*, don't fly. See [Troubleshooting](#7-troubleshooting).

### Erase old test recordings

Start each launch day with empty storage, so the real flight is easy to find.

```
py tools/download_flight.py COM8 --erase
```

It lists everything on the board and asks you to type `ERASE` to confirm.
**Download anything you want to keep first** (section 5). Erasing can't be
undone.

---

## 4. At the pad

1. Load the rocket on the rail.
2. Switch the avionics **ON** (the power switch on the av bay).
3. That's it. The board **arms itself** two seconds after power-on and waits for
   the launch. Nothing needs plugging in.

How it decides things, so you know what to expect:

- **Launch:** it starts recording when it feels more than **3 g** for a tenth
  of a second, or sees the altitude rise more than **15 m**. The 2 seconds
  before liftoff are saved too.
- **Bumps on the pad:** if something sets it off (someone knocks the rocket)
  but it never climbs higher than **10 m**, it keeps that short file and
  **re-arms itself**. A bump while loading can't make it miss the real launch.
- **Landing:** about **5 seconds after touchdown**, once the altitude stops
  changing, it closes the file. The board then stays put until it's switched off,
  so carrying the rocket back can't overwrite anything.

---

## 5. After the flight: getting the data out

**Your data is safe once the rocket has landed.** The board saves to its own
memory every half-second, and switching it off doesn't erase anything. You can
power it down as soon as you recover the rocket, or leave it on.

1. **Open the av bay** and plug the board's **USB-C port** into the laptop.
   (The power switch can be on or off; USB powers it.)
2. **Open a terminal** in the NMLI-main folder (section 2c).
3. **List the flights on the board:**

   ```
   py tools/download_flight.py COM8 --list
   ```

   You'll see something like:

   ```
   # flights:
   #   flight_001.bin    29112 bytes     605 records  ~12.1 s
   #   flight_002.bin   115280 bytes    2401 records  ~48.0 s
   ```

   **The real flight is the long one**, usually 30 seconds or more. Files of
   about **12 seconds** are bumps from handling. Ignore them.

4. **Download that flight by its number:**

   ```
   py tools/download_flight.py COM8 --flight 2
   ```

   It takes a few seconds. You'll get a short summary:

   ```
   Saved data/flight_002.csv  (2401 records, all checksums OK)

   Max altitude above ground: 227.7 m (747 ft) at t = 8.62 s  (BMP581)
   BMP388 max altitude:       227.3 m at t = 8.60 s  (apogee difference +0.4 m)
   Max total acceleration: 6.1 g at t = 2.14 s
   ```

   A window with the graphs then opens.

5. **Your files** are in the **data** folder inside NMLI-main:
   - `flight_002.csv`: every reading, opens in **Excel** or Google Sheets.
   - `flight_002.png`: the graphs, ready to drop into a report or slide.

To look at a flight again later, with no board needed:

```
py tools/download_flight.py --file data/flight_002.csv
```

> **Why use the number instead of "latest"?** Once it's plugged in, the board
> powers up and arms itself again. If it's bumped on the table, it can record a
> new 12-second "bump" file, which then becomes the latest one. Picking the
> flight by number always gets the right one.

---

## 6. Understanding the results

### The graphs

- **Top: altitude above the launch pad** (metres). The solid line is the main
  barometer (BMP581) and the dashed line is the backup (BMP388). They should
  nearly overlap. The red triangle marks **apogee**, the highest point.
- **Bottom: total acceleration** (g). The spike at the start is the motor burn.
  1 g means sitting still, and close to 0 g means coasting or falling freely.

### The spreadsheet columns

| Column | Meaning |
|---|---|
| `t_s` | Time in seconds since the recording started (2 s before liftoff) |
| `agl_m` | **Altitude above the pad** in metres (main barometer) |
| `p_hPa`, `temp_C` | Air pressure and temperature from the main barometer |
| `ax_g`, `ay_g`, `az_g` | Acceleration along each axis of the board, in g |
| `gx_dps`, `gy_dps`, `gz_dps` | Rotation rate around each axis, in degrees per second |
| `baro_ok`, `imu_ok` | 1 = that sensor's reading was good, 0 = it failed for that sample |
| `agl2_m`, `p2_hPa`, `temp2_C`, `baro2_ok` | The same, from the backup barometer (BMP388) |

To convert metres to feet, multiply by 3.281.

---

## 7. Troubleshooting

| What you see | What to do |
|---|---|
| `'py' is not recognized` (Windows) | Python isn't installed, or "Add to PATH" wasn't ticked. Re-run the installer and tick it. Or try `python` instead of `py`. |
| `No module named 'serial'` (or numpy / matplotlib) | Step 2d didn't finish. Run it again. |
| `COM8 is already in use` | Another program has the board open, usually the VS Code serial monitor or another terminal running this script. Close it and try again. |
| `Couldn't open COM8` | Wrong port name. Check Device Manager again (section 3); the number can change when you use a different USB port. |
| The board never appears in Device Manager | Try another USB-C cable (it must carry data) and another USB port. |
| `Timed out waiting for the dump` | Unplug the USB, wait 5 seconds, plug it back in, and run the command again. |
| `Board says: # no such flight` | Check the number with `--list`. |
| `some were damaged` warning | The USB transfer glitched. Run the same command again; it retries automatically, and a second run usually comes through clean. |
| The flight is only ~12 s with a flat altitude | That's a bump file, not the flight. Use `--list` and pick the long one. |
| A sensor shows *not found* in `--status` | A loose connection. Don't fly. Hand it to the avionics team. |

---

## 8. For developers

### Hardware

| Part | Role | I2C address |
|---|---|---|
| Seeed XIAO ESP32-C3 | Microcontroller, 4 MB flash (about 1.4 MB for flights), LiPo charger | — |
| Adafruit BMP581 (#6407) | Main barometer, used for launch and landing detection | 0x47 |
| Adafruit LSM6DSOX (#4438) | IMU, ±16 g / ±2000 dps, used for launch detection | 0x6A |
| Adafruit BMP388 | Second barometer, logged only (optional; the board runs without it) | 0x77 |
| PKCELL LP801735 400 mAh LiPo | Soldered to the XIAO's **BAT+ / BAT−** pads on the underside | — |

**Wiring:** all sensors share one I2C bus over STEMMA QT cables or hard-wired
pins. XIAO **3V3 → VIN, GND → GND, D4 → SDA, D5 → SCL**. QT wire colors:
black = GND, red = power, blue = SDA, yellow = SCL. Never connect the battery
to the 5V or 3V3 pins.

### Building and uploading the firmware

1. Install **VS Code** and the **PlatformIO** extension.
2. Open this folder in VS Code (*File → Open Folder*).
3. Click the **→ Upload** arrow in the bottom status bar. The first build
   downloads the libraries, so it takes a few minutes.
4. If the upload can't find the board, hold the XIAO's **B** (boot) button
   while plugging in the USB, then upload again.

Other PlatformIO environments in `platformio.ini`:

- `sensor_compare`: BMP581 vs BMP388 noise test (`tools/compare_capture.py`
  plots it).
- `sensor_readout`: plain live sensor readout.

### Serial commands

Open the PlatformIO serial monitor at 115200 baud (the plug icon in the status
bar) and type:

| Command | What it does |
|---|---|
| `help` | List commands |
| `status` | Sensors, sample rate, flight state, storage |
| `arm` | Wait for launch and record automatically (the power-up default) |
| `arm test` | Same, but any trigger, even a shake, ends in LANDED, for bench testing |
| `disarm` | Bench mode: nothing records automatically |
| `launch` | Pretend a launch was just detected (only while armed) |
| `start` / `stop` | Manual recording (only while disarmed or landed) |
| `list` | List flight files |
| `dump [n]` | Print a flight as CSV (latest if no number) |
| `delete <n>` | Delete one flight |
| `live` | 5-per-second live readout of every sensor (`live` again stops it) |
| `format YES` | Erase all flights (disarm first) |

### How flight detection works (`src/flight.cpp`)

- Samples every sensor at **50 Hz**. On the pad, the last **2 s** stay in RAM,
  and ground pressure is tracked with a 10 s moving average to follow weather
  drift.
- **Launch:** |a| > 3 g for 5 samples in a row, *or* altitude > 15 m for 5
  samples in a row. A new file starts with the 2 s pre-launch buffer.
- **Landing:** at least 10 s after launch, altitude steady within 1.5 m for
  5 s, and near the ground (below 30 m, or 25% of apogee if that's higher).
  Hard stop after 300 s.
- **False trigger:** if the "flight" never got above 10 m (and the barometer
  worked), the file is kept and the board re-arms immediately. `arm test` and
  `launch` skip this so bench tests end in LANDED. If storage drops below
  about 3.5 minutes of space, false-trigger files are deleted to protect room
  for the real flight.
- **Storage** (`src/flightlog.cpp`): LittleFS. Each flight gets its own file
  (`flight_NNN.bin`: 32-byte header, then 48-byte records), written every ~0.5 s
  and flushed so a power cut loses at most half a second. The firmware never
  formats or erases on its own (apart from the false-trigger rule above).
  Version 1 files (40-byte records, from before the BMP388) are still readable.
- **Download** (`dump`): every CSV line ends with an XOR checksum (`*XX`).
  `tools/download_flight.py` verifies every line and re-downloads if anything
  was damaged.

### Project layout

```
platformio.ini          build settings and libraries
src/main.cpp            setup, 50 Hz sampling loop, serial commands
src/sensors.*           BMP581, LSM6DSOX, BMP388 drivers
src/flight.*            launch / landing / false-trigger state machine
src/flightlog.*         flight files on the onboard flash, CSV dump
src/compare/            bench sketch: BMP581 vs BMP388 noise comparison
src/readout/            bench sketch: live sensor readout
tools/download_flight.py   download + plot flights, status, erase
tools/compare_capture.py   capture + plot the sensor comparison
tools/requirements.txt     Python add-ons (pyserial, numpy, matplotlib)
data/                   downloaded flights (CSV + PNG)
```
