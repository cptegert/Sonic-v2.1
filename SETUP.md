# Setup and uploading firmware (Windows / Linux / macOS)

One firmware for all robots (Sonic, Shadow, Knuckles). Which robot a board is,
is stored on the ESP32 itself (see `src/robot_config.h`).

## 1. One-time setup

1. Install **VS Code** and the **PlatformIO IDE** extension.
2. Get the code: `git clone https://github.com/cptegert/Sonic-v2.1.git`
   (or `git pull` in an existing copy - you need the latest `main`).
3. Open the folder in VS Code. PlatformIO installs everything else by itself on
   the first build (ESP32 platform 8.0.0, libraries): the exact versions are
   pinned in `platformio.ini`. The first build takes a few minutes.
   - Build errors about Wi-Fi / network headers mean an old ESP32 platform:
     make sure you have the latest `platformio.ini` (`git pull`), then build again.
4. Windows: if the robot does not show up as a COM port, install the
   **CP210x USB driver** (Silicon Labs).

## 2. Upload to a robot

Connect the robot by USB, **battery off**.

### Easiest: VS Code
1. PlatformIO status bar: environment `env:robot` (the only one).
2. Click **Upload** (→).
3. The board keeps its stored identity. A new / erased board starts as
   `Robot-xxxx`: open the **Serial Monitor** (plug icon, 115200) and type
   `name sonic` (or `shadow`, `knuckles`) + Enter. The robot saves it and restarts.
4. Check: type `name` in the Serial Monitor:
   `robot: Sonic-X  key=sonic  bluetooth=Sonic-X  wifi=Sonic-X-log  stored=1`

### Or with the upload tool (detects the robot, sets the identity)
Run in the project folder (a terminal in VS Code):

- Windows:
  ```
  %USERPROFILE%\.platformio\penv\Scripts\python.exe tools\robot.py upload
  ```
  (PowerShell: `& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" tools\robot.py upload`)
- Linux / macOS:
  ```
  ~/.platformio/penv/bin/python tools/robot.py upload
  ```

New board: add `--robot sonic` (and `--erase` for a used ESP32).
`tools/robot.py info` only shows which robot is connected.

## 3. Live logging over Wi-Fi: the dashboard

- **Linux:** `tools/log.sh shadow` (or `sonic` / `knuckles`) joins the robot's
  Wi-Fi by itself and opens the dashboard in the browser (http://localhost:8770).
- **Windows:** join the robot's Wi-Fi in the Windows Wi-Fi menu
  (`Shadow-log` / `Sonic-X-log` / `Knuckles-log`, password `sonicx123`), then run
  `tools\log.bat sonic` (or `shadow` / `knuckles`).

`roblog` without a name waits until any robot's Wi-Fi is in reach (switch the robot
on) and then starts. Recording is always on while connected.

**Test drive** (top of the dashboard): choose "I start the robot" (app / start button)
or "The laptop starts it", set the duration, press **Start test**. It ends by itself
when the time is up (the robot is stopped) or with **End test**; you get a summary
(laps, best / median, trouble, wall margin) and it is kept per track.

**Competition:** the robot keeps a **diary** in its own memory (every drive, lap
times and trouble, speed map, marks) - no laptop needed. After a round: connect,
robot stopped, "Robot's diary" -> **Read**.

The dashboard shows everything live and records to `crashlogs/`:
- **Marks:** buttons for wrong way / right way again / tipped / stuck / crash … and
  your own notes. They are saved with the exact time and sent to the robot. While
  "wrong way" is on, the robot does not learn laps or its speed map.
- **Track:** pick or create a named track at the top. The robot keeps a speed map
  and a lap mark per track (up to 6). A new track name = it learns from scratch.
- **Build your track from tiles** (third tab, "Tiles"): pick straight / 90° turn /
  ramp (arrow = uphill) / bridge, click squares to place, click again to turn.
  Put the robot on its start tile with the Robot tool and enter the tile size.
  Before each drive press **Place robot for the next drive** on the map and click
  the tile where the robot stands (click again to turn it). The robot's data is then
  placed on your track. After 8+ laps with a good match the robot's steering is
  calibrated, which makes its own guesses for new tracks better.
  ("Draw freely" and "Describe", e.g. `S3 L90 S1 H1 L90`, also work.)
- **Speed calibration:** drives several speeds (robot on the track, main switch OFF,
  phone app closed), scores laps per minute, and "Apply" saves the best speed on the
  robot. Pause waits after the current run (battery swap).
- **Speed learning** (dashboard section "Speed learning", current mode also at the top):
  - *Off*: set speed everywhere; what was learned is kept, not used, not changed.
  - *Use, don't learn*: drives with what it learned, changes nothing (competition).
  - *Learn: slow down only*: slows down per part of the track where it gets into
    trouble (wall < 15 cm, reversing, stuck, sliding wider).
  - *Learn: slower + faster*: also up to +25 % where it stayed clean with room to the
    walls; backs off and remembers the limit if that causes trouble.
  Saved on the robot per track (survives power-off); switching modes never deletes
  it, only "Reset learning". It learns from the first lap mark on once the track's
  lap time is known, also from laps that went wrong. Per robot.
- **Rename** a track next to the track list: renamed on the connected robot now and
  on the other robots when they connect next.
- **Dirty wheels:** the robot notices when a part of the track gets closer to the
  wall than usual (sliding wider) and slows down there. After cleaning the wheels
  press **Wheels cleaned**: the slowed parts recover at once. The blue "margin" line
  in the laps chart falling lap after lap = time to clean.
- **Wrong-way detection** (logging only): the robot compares its steering and wall
  distances with the learned lap, forwards and backwards. The panel compares that
  with your Wrong way / Right way marks. A figure-8 looks the same backwards, so
  it can't work there - the panel tells you.
- Laps with their trouble, speed along the lap, track parts, sensors, robot log,
  command line. Click a section title to fold it away.

One program at a time talks to the robot (close the dashboard before
`auto_run.py` / `batch_run.py`). Old terminal viewer: `tools/log.sh shadow term`
or `tools\log.bat shadow term`.

## Turn around, auto turn-around, grip on/off (branch `turnaround`)

Everything here is **off by default**: with this firmware the robot drives exactly as
before until you switch something on.

**Shadow only for now** (2026-11-29): speed learning and turn-around work only on the
robot with identity `shadow`. On Sonic / Knuckles this firmware keeps speed learning
OFF and refuses `turn` / `uturn` (the answer says "Shadow only for now"). Lap times,
logging and wrong-way *detection* (logging) still run everywhere. To allow another
robot later: `experimental` in `PROFILES`, `src/robot_config.cpp`.

- **Turn around now:** dashboard "Turn around & grip" → **Turn around now**, or the
  command `turn`. Only while driving autonomously. The LED is **yellow** while turning.
  The turn: forward with full lock towards the side with more room until something is
  close in front, short pause, reverse with the other lock (blind: no rear sensors),
  pause, forward again … until it looked at a wall and now sees far ahead again
  (max 5 forward steps / 7 s, then it just drives on).
- **Auto turn-around:** `uturn on` / `uturn off` (saved on the robot). Turns when the
  wrong-way detection is sure for 1 s (backwards match ≥ 60 %), not in the first 6 s of
  a drive and not within 10 s of the last turn. **Never on a track that looks the same
  driven backwards** (figure-8): `uturn` shows how much the current track does.
  The wrong-way data is now saved per track, so after it has learned the track once
  (a few regular laps), the detection works from the start of the next drive.
- **Tuning the turn:** `uturn spd 30` (forward speed %), `uturn rev 600` (ms per
  reverse step), `uturn fwd 1500` (ms per forward step at most), `uturn front 18`
  (cm in front that ends a forward step). Saved on the robot.
- **Grip compensation on/off:** `grip on` / `grip off` (default on, as before). It
  only does anything while speed learning is *Learn: …*.

### Switching it off from the PHONE mid-race (no app change needed)

Three controls in the **current** app layout did nothing (no color sensor code, no
gyro). With this firmware they do this – **on Shadow**:

| App page | Control in the app | Now means |
|---|---|---|
| Color page, left | **Speed learning:** ON / OFF | **Learning** – OFF = learns nothing more, still uses what it learned (if Use map is ON). ON = learns again (the learn mode it had; switches Use map ON too) |
| Color page, right | **Grip:** ON / OFF | **Grip / traction compensation** (only acts while learning is ON) |
| Color page, left | **Auto U-turn?** ON / OFF | **Auto turn-around** – OFF also stops a turn that is running. **False U-turns → this OFF** |
| Color page, right | **Use map:** ON / OFF | **Use what it learned** – OFF = set speed everywhere at once, nothing learned (learning goes OFF too). **Strange speeds / braking in odd places → this OFF** |
| Parameter page | button next to **Turn around now** (was "Calibrate mpu/compass") | **Turn around now** (while driving autonomously) |

- Works while driving: switch pages with the **Page** button, flip the switch.
- The switches also follow the dashboard / commands (e.g. `map off` → Color detection
  goes OFF in the app).
- Changed mid-drive = saved on the robot when the drive ends (main switch OFF), so no
  flash write slows the loop during the race. Battery pulled while driving = the
  change is lost: flip it again.
- On Sonic (or with the `main` firmware) these controls do nothing / jump back to OFF.
- **Panic = Use map OFF + Auto U-turn OFF**: Shadow then drives exactly like the
  normal firmware.
- The map you **draw in the dashboard** is laptop-only (for looking at the data). The
  robot never gets it and does not drive by it; "Use map" is what the robot learned
  by itself while driving.
- **Check at the desk before the race:** flip each one and look at the dashboard robot
  log: `app: speed learning switch OFF` → `speed map: OFF`, `app: auto turn-around
  switch ON` → `auto turn-around ON`.
- **New names in Shadow's app** (`turnaround` firmware): the labels were changed
  directly in the layout bytes, not in the editor (same elements, same variables).
  The app downloads the layout when it connects, so the new names appear by
  themselves. **Check at the desk:** Shadow connects in the app, main switch and
  sliders work, the three renamed controls show the new names. If the app does not
  connect or looks wrong → `git checkout main` → Upload (old layout) and tell us.
- Sonic's app keeps the old names (these features are Shadow only).

### RemoteXY app buttons for these (optional)
In the RemoteXY editor, in **both** projects (Sonic and Shadow), add these elements,
**same names, same order, same types** (main page is best for the button). Sonic needs
them too because both apps share one variable layout in the firmware; on Sonic they do
nothing (put them on its last page, the text shows "Shadow only"):

| # | Element | Variable name | Settings |
|---|---|---|---|
| 1 | Button | `TURN_AROUND_button` | caption "TURN" |
| 2 | Switch | `auto_turn_switch` | caption "Auto turn" |
| 3 | Switch | `grip_switch` | caption "Grip" |
| 4 | Select | `learn_mode_select` | 4 positions: Off / Use / Learn slow / Learn +fast |
| 5 | Text string (output) | `turn_info` | length 21 |

Then send the two generated code files (whole files). The GUI arrays go into
`src/RemoteXY_GUI_Sonic.h` / `src/RemoteXY_GUI_Shadow.h`, the struct order is checked
against `src/RemoteXY_Config.h`, and `APP_CONTROLS` is set to 1. **Do not** set it to 1
without the new GUI arrays: the app's values would be shifted.

## 4. RemoteXY app

After a name change the phone may still show the old Bluetooth name (cache):
delete the robot in the app and scan again; if needed switch the phone's
Bluetooth off and on.

## Serial Monitor

PlatformIO's Serial Monitor (plug icon in the status bar) opens in the terminal
panel: click into it, type the command, press Enter. Typing is visible and the
line is sent on Enter thanks to `monitor_echo` / `send_on_enter` in
`platformio.ini` (needs the latest `git pull`).
Opening the monitor restarts the robot; wait a few seconds until it has started.

## Useful serial commands (Serial Monitor, 115200)

`name`, `params`, `sensors`, `scan`, `log`, `status`, `track [name]`, `map`, `grip [on|off]`, `turn`, `uturn [on|off]`, `mark <text>`, `save`, `help`
