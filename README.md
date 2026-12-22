# Robot serial telemetry reader

The robot is connected through an **ATEN USB-to-Serial Bridge on COM16** (115200 8N1).
It broadcasts framed telemetry about 7-8 times per second. The bytes are mostly ASCII,
but each message is wrapped in binary framing, which is why it looks unreadable in a
plain terminal.

## Wire format

```
AA 54 <len> <payload[len]> <checksum>
```

| Field      | Size   | Meaning                                                    |
|------------|--------|------------------------------------------------------------|
| sync       | 2      | fixed `0xAA 0x54`                                          |
| length     | 1      | payload length in bytes (max 255)                          |
| payload    | length | ASCII text, e.g. `core_data{0 0 1 88 1}`                   |
| checksum   | 1      | `len XOR payload[0] XOR payload[1] ... XOR payload[len-1]` |

Payload shapes:

- `name{ token token ... }` - list of numbers / tokens
- `name:{ D0 02 26 F5 }` - 4-byte block sent as two-digit hex digits (`base_data`);
  the monitor converts it to decimal values and a plain 32-bit number
  (`208, 2, 38, 245`, 32-bit number `3489801973`). It is constant, so it is a
  fixed code/ID rather than a changing measurement.
- `name:value` - single value (`fitness_score:0.069182`)

The monitor also converts date tokens (`20240914` -> `2024-09-14`) and prints all
numeric fields as plain labeled decimal values. Observed message types:
`base_data`, `core_data`, `battery_info`, `check_sensors`, `current_info`,
`fitness_score`, `wheel_status`.

## Usage

```powershell
# Liveness check ("ping")
python robot_monitor.py --ping

# Live readable stream (Ctrl+C to stop)
python robot_monitor.py

# Listen for 5 seconds
python robot_monitor.py --duration 5

# Machine-readable NDJSON, and optionally log to a file
python robot_monitor.py --json
python robot_monitor.py --jsonl telemetry.jsonl

# Decode a previously captured raw binary file
python robot_monitor.py --decode-file capture.bin

# Override port/baud if needed
python robot_monitor.py --port COM16 --baud 115200
```

Example output:

```
PING COM16 @ 115200 baud ...
PONG from COM16 (first frame received in 0.10s)
LINK OK: 15 valid frames in 2.12s (7.1 fps), bad checksums: 0

[20:59:02.600] core_data       | values: [0, 0, 1, 87, 1]
[20:59:02.709] fitness_score   | 0.061350
[20:59:04.126] wheel_status    | values: [1, 113, 11, 28, 33, 26, 27, 0, 0] | "amps_6.5_7N" | date: 2024-09-14
[20:59:04.127] base_data       | values: 208, 2, 38, 245  (32-bit number: 3489801973)
[20:59:04.127] current_info    | values: [39730, -907, 9451, 0, 1]
[20:59:04.566] battery_info    | cbak: [38400, 240, 6, 27000, 27000, 23703, 1]
```

Requires Python 3 with `pyserial` (already installed here).

## Controlling the robot (`reeman_control.py`)

The REEMAN 3.0 SDK (`sdk/新英文3.0sdk/`, extracted docs in `sdk_text/`) shows the
robot accepts ASCII commands in the same `AA 54 <len> <payload> <xor>` frame on the
same COM16 link, and sends replies back the same way.

```powershell
python reeman_control.py                      # interactive control shell
python reeman_control.py status               # hostname, mode, ip, pose, map, speed
python reeman_control.py pose                 # current pose
python reeman_control.py raw "hostname:get"   # send any SDK command
python reeman_control.py stop                 # move[0,0]
python reeman_control.py forward 30           # MOVE ROBOT: forward at 30%
python reeman_control.py turn 20              # MOVE ROBOT: spin in place
python reeman_control.py goto A               # MOVE ROBOT: navigate to point A
```

Shell commands: `status`, `hostname`, `model`, `ip`, `pose`, `map`, `speed`,
`battery`, `query <cmd>`, `raw <cmd>`, `forward [speed]`, `backward [speed]`,
`turn <rate>`, `move <lin> <ang>`, `stop`, `goto <point>`, `goto-xy <x> <y> <rad>`,
`pause`, `resume`, `cancel`, `dock`, `undock`, `reloc`, `reloc-name`, `setspeed`,
`mode`, `tolerance`, `stoptime`, `heartbeat`, `help`, `exit`.

Python API:

```python
from reeman_control import ReemanRobot
import time

bot = ReemanRobot()            # auto-detects COM16 @ 115200
print(bot.hostname())          # ['sys:boot:fbot23d-250325-006-001']
print(bot.pose())              # ['nav:pose[0.36,0.09,-1.78]']
bot.forward(30); time.sleep(1); bot.stop()
bot.close()
```

Motion/navigation commands physically move the robot; read-only queries were used
to verify the link. Current robot state: hostname `fbot23d-250325-006-001`,
navigation mode, Wi-Fi `Robotika@test` IP `10.7.101.254`, max speed `1.00`,
pose `[0.36, 0.09, -1.78]`.

## Arrow-key desktop remote (`reeman_remote.py`)

A tkinter GUI remote controller with live pose/telemetry display:

```powershell
python reeman_remote.py                  # opens the controller window
python reeman_remote.py --speed 25       # start slower
python reeman_remote.py --rate 10        # continuous command rate in Hz (default 10)
python reeman_remote.py --obstacle-distance 0.8   # lidar stop distance in meters (default 0.8)
python reeman_remote.py --no-lidar       # disable lidar obstacle stop
python reeman_remote.py --host 10.7.101.254   # robot IP for the map viewer / navigation
python reeman_remote.py --robot-radius 0.25   # clearance radius for A* planning in meters (default 0.25)
python reeman_remote.py --dry-run        # preview UI without serial/robot movement
```

Because each `move[...]` frame is only one timed motion step on the robot, the
controller continuously re-sends the current velocity command at `--rate` Hz
(default 10 Hz) for as long as an arrow key is held, and sends `move[0,0]` the
moment the key is released. Motion is immediate (no easing/ramp).

**Diagonal driving is not supported:** the robot's serial protocol defines
`move[distance,angle]` as either a straight move OR a turn (one of the two must
be 0; the robot cannot walk a true arc, and `move[30,30]` is ignored). The
controller therefore only sends straight forward/backward or turn-in-place
commands. If a forward/back key is held together with a turn key, the
forward/back motion takes priority and the turn key is ignored.

Controls:
- **Up / Down**: drive forward / backward while held (continuous stream, release = stop)
- **Left / Right**: turn in place while held
- **Space**: emergency stop (or click the big STOP button)
- **+ / -**: adjust speed 1-100 (default 35)
- **T**: invert left/right turn direction if the robot turns the opposite way
- **START MAPPING / SAVE MAP** buttons: switch to mapping mode and save the map
- **VIEW MAP / LIVE LIDAR / NAVIGATION (A\*)** buttons: open the map viewer, live lidar view, or the navigation window
- **Esc**: stop and quit

### Lidar obstacle stop
On startup the controller sends `switch_lidar[on]` and reads the robot's
`laser[<meters>]` front-distance frames (about 1.5 Hz). The front distance is
shown in the telemetry panel and in a banner at the top of the window. If it
drops below `--obstacle-distance` (default 0.8 m), forward motion is blocked
immediately, `move[0,0]` is streamed continuously while the forward key stays
held (so the robot stops even if you keep pressing), and the top banner turns red
with **OBSTACLE AHEAD - FORWARD BLOCKED**. Reversing and turning in place remain
available so you can back away from the obstacle. The controller resumes forward
motion once the path is clear again. Lidar reporting is switched off
(`switch_lidar[off]`) on exit.

### Mapping
- **START MAPPING** sends `model:mapping`; the robot enters mapping mode
  (`model:2`) and the status line shows that mapping is active.
- Drive around with the arrow keys to map the area.
- **SAVE MAP** stops the robot, sends `save_map`, and the robot returns to
  navigation mode (`model:1`); the status line confirms the map was saved.
  **SAVE MAP** is only enabled while the robot reports mapping mode.
- **LIVE LIDAR** opens a real-time robot-centred lidar plot. It polls the robot's
  web API `GET http://<host>/reeman/laser` (world-frame scan points) and uses the
  streamed pose (or `GET /reeman/pose` as fallback) to redraw the cloud several
  times per second with the robot's heading pointing up. It shows range rings
  (Range -/+ to change), the nearest point, and the closest point in the front
  ±15° cone; points closer than the `--obstacle-distance` limit are highlighted
  red/orange and the status line warns **OBSTACLE AHEAD**.
- **VIEW MAP** downloads the current map image from the robot's web API
  (`GET http://<host>/reeman/current_map` then
  `POST http://<host>/download/export_map` with `{"name": "<map id>"}`) and opens
  it in a zoomable viewer window (Zoom -/+, Fit, Refresh). The exported PNG is
  also saved to `./maps/<map-id-or-alias>.png`. The viewer opens automatically
  after **SAVE MAP** finishes, and **Refresh** reloads the latest map while mapping.
  The robot IP defaults to `10.7.101.254` (or the IP reported by `ip:request`),
  override with `--host`.

### Navigation mode (A* waypoints on a saved map)
**NAVIGATION (A\*)** opens a window where you pick one of the saved map PNGs in
`./maps` (maps downloaded by **SAVE MAP** / **VIEW MAP**), place ordered
waypoint nodes on it, and let the robot drive the route while avoiding obstacles.
Planning lives in `reeman_nav.py` (`NavMap`).

1. **Select the map.** The dropdown lists local `./maps/*.png` files. The status
   line shows the robot's current map (`GET /reeman/current_map`) and whether the
   selected map matches it. Start navigation only on the robot's current map.
2. **Calibrate the map** (once per map; saved to `./maps/<map>.calib.json`).
   - **Auto-calibrate**: needs the real robot on the selected (current) map. It
     fetches `/reeman/pose` and `/reeman/laser`, then fits `resolution` (m/px),
     `origin_x` and `origin_y(top)` (world y at the image's top row) so the laser
     scan lines up with the dark wall pixels. Blue dots are the live scan; red
     dots are scan points closer than `--obstacle-distance`. Check that the dots
     sit on the walls.
   - **Manual calibration**: enter `res(m/px)`, `origin_x`, `origin_y(top)` and
     click **Apply calib**. Pixel/world mapping:
     `px = (x - origin_x) / res`, `py = (origin_y - y) / res`.
   - Automatic fitting assumes the map is axis-aligned with the robot's world
     frame (x right, y up / image rows flipped). If the laser overlay doesn't
     line up, use manual calibration.
3. **Place nodes.** Left-click on light/free map pixels to append waypoint nodes
   (clicks snap to the nearest free pixel); right-click removes the nearest node;
   **Undo node** / **Clear nodes** edit the list. Zoom with **Zoom -/+** and
   **Fit**.
4. **Plan (A\*)** previews the route (yellow) from the robot's pose through the
   nodes without moving the robot. **START NAVIGATION** drives it; **STOP** (or
   Space, Esc/close, or pressing a manual arrow key) cancels immediately and sends
   `move[0,0]`. After a manual-takeover press, press the arrow key again to drive.
5. **While driving**, the window shows the pose, active node (lime outline), the
   current A* leg, live scan dots and any temporary obstacles (orange circles).

**How it plans and drives:**
- Map pixels with brightness > 200 are free space; walls and teal unknown area are
  blocked. A* runs on the 8-connected grid with diagonal corner cutting
  prevented, obstacles/walls inflated by the robot radius (`--robot-radius`,
  default 0.25 m), and the raw cell path is string-pulled/smoothed into short
  straight segments. Multi-node routes are visited in order; each leg is
  replanned from the current pose and a node counts as reached within 0.15 m.
- Driving stays on the USB serial link: the follower picks a point 0.35 m ahead
  along the path and sends discrete `move[0,±deg]` turns (max 12° per step, pivot
  when heading error exceeds 10°) and `move[step_mm,0]` straight steps
  (40-120 mm), waiting on `move:done` or an expected duration. It never sends a
  combined linear+angular command. Pose comes from fresh serial
  `nav:time_pose` when available, otherwise from HTTP `/reeman/pose` polling.
- **Obstacle avoidance**: lidar is enabled as in manual mode. Before each forward
  step, if the serial lidar front distance is below `--obstacle-distance`, the
  robot stops, records the obstacle as a temporary disc on the map, and replans
  A* around it (up to 8 replans per leg; it stops if no alternate path exists).
  Turning in place is allowed while replanning. If lidar data goes stale, forward
  motion is held at stop and navigation aborts after 3 s; a 10 s stall watchdog
  also stops the robot if the pose does not change while commanded. Navigation
  refuses to start in mapping mode or without fresh lidar.

**Limitations / safety:** this is local, map-based planning only. It does not
rotate the map, and the automatic calibration only tries the standard axis
alignment. Partial maps can contain disconnected free regions (you'll see "No
A* path"). The temporary obstacle is a conservative disc placed in front of the
robot from the lidar distance and is kept for the current leg. Calibrate carefully
and verify the laser overlay before driving; keep the robot in view and be ready
to press **STOP** / Space. `--dry-run` can open the navigation window and plan on
a manually calibrated map, but cannot auto-calibrate or read real lidar.

The window shows pose (streamed at 4 Hz via `nav:get_pose[on]`), hostname, mode,
network, lidar front distance, battery, wheel status, current info, sensors, and
fitness score. Losing window focus while keys are held automatically sends
`move[0,0]`, and closing the window stops the robot and restores
`nav:get_pose[off]` and `switch_lidar[off]`.

## REEMAN SLAM Studio (`reeman_slam_studio.py`)

A complete PySide6 + pyqtgraph desktop application built on top of the robot's
**onboard SLAM** (no independent SLAM backend). It combines the map viewer,
localization health monitor, map management, relocalization, manual mapping,
autonomous frontier exploration, and waypoint navigation in one window.

Install the Python requirements once:

```powershell
pip install -r requirement_slam.txt
```

Run:

```powershell
python reeman_slam_studio.py                    # auto-connect HTTP + serial
python reeman_slam_studio.py --no-serial        # HTTP only (read-only live view)
python reeman_slam_studio.py --no-connect       # start offline, connect from Robot tab
python reeman_slam_studio.py --port COM16       # force serial port (default: auto)
python reeman_slam_studio.py --host 10.7.101.254
python reeman_slam_studio.py --speed 25 --obstacle-distance 0.8 --robot-radius 0.25
```

The serial port is auto-detected (`robot_monitor.auto_port()`; currently the ATEN
USB-serial bridge can enumerate as COM16 or COM9). Only one program may hold the
serial port at a time, so close `reeman_remote.py` / `robot_monitor.py` before
connecting. HTTP is used for sensors/maps (`/reeman/pose`, `/reeman/laser`,
`/reeman/speed`, `/reeman/base_encode`, `/reeman/current_map`,
`/reeman/map_list`), map operations, calibration data, and relocalization; **all
motion and mapping-mode commands are serial-only**.

### Layout

- **Map view (right)**: onboard SLAM map PNG rendered in calibrated world metres
  (white = free, teal = unknown, dark = wall), live world-frame LiDAR points (cyan),
  robot dot + heading (green), observed trajectory (green line), A* path (magenta),
  frontiers (orange rings), waypoints + names (yellow), current goal (red square).
  Toolbar: **Fit map**, **Center on robot**, **Follow robot**, **Show frontiers**
  toggle, **Export view PNG**, live cursor readout.
- **Robot** tab: HTTP host connect/disconnect, serial port connect/disconnect, live
  pose/laser/speed/battery/current-map details, and a **Localization health** panel
  (HTTP/serial link, pose freshness, laser freshness, loaded map vs robot current
  map, robot pose in free space, laser-to-wall scan alignment, pose jump detection,
  E-stop switch `emergencyButton`, battery, serial front lidar). The top pill shows
  overall localization status.
- **Maps** tab: robot map list (refresh, download current, download selected, apply
  to robot, rename alias, move to trash, import local PNG), local `maps/` list
  (load/reload), calibration fields (resolution, origin_x, origin_y), manual apply,
  live **Auto-calibrate** (background pose+laser fit, saved as `<map>.calib.json`),
  and map coverage statistics.
- **Drive / Map** tab: **START MAPPING** (`model:mapping`), **SAVE MAP** (stop +
  serial `save_map`, returns to navigation and downloads the new map), teleop
  buttons + arrow keys with speed slider, LiDAR obstacle stopping toggle/red banner
  (stop distance), invert-turn, and STOP. Manual motion streams `move[<speed>,0]`
  / `move[0,<speed>]` at 10 Hz and stops immediately on key release. Forward is
  blocked below the obstacle distance and whenever LiDAR data is missing/stale;
  reverse and turn remain available. Arrow keys are captured at application
  level, so they still drive when a slider, spin box, scroll area or button on
  the Drive / Map tab has keyboard focus (text fields are left alone).
- **Navigate** tab: click-to-add world-coordinate waypoints (snapped to free map
  cells), rename/undo/remove/clear, persistent per-map routes
  (`maps/<mapstem>.routes.json` with `{"active": [...], "routes": {...}}`), robot
  radius + lookahead + heading tolerance (`Heading tol (°)`, default 35°),
  **Plan preview** (A* path shown in magenta), **Start navigation**, **Stop
  task**. Preview and navigation plan around both mapped walls and fresh
  LiDAR-observed obstacles inside mapped free space, so the route bends around
  obstacles instead of always going straight. Because the robot cannot drive
  diagonally (turns and forward steps are separate commands), it only turns
  when the path heading error exceeds the tolerance and otherwise drives
  forward. If the straight-ahead path is blocked by an obstacle disc (for
  example right after an obstacle stop/replan), the follower turns onto the
  detour even inside the heading tolerance. A front-lidar obstacle stop adds a
  temporary obstacle, stops, and replans A* around it; replans reset after
  progress along the leg.
- **Explore** tab: autonomous frontier exploration of the robot's onboard map.
  Requires the robot to be in **mapping mode**; parameters: min frontier cluster
  cells, live map refresh period, time limit, max goals, auto SAVE MAP on finish.
  The app periodically downloads the live exported current map, refreshes the
  overlay without resetting your zoom, finds free/unknown frontier clusters,
  plans A* paths, and drives the robot over serial. Unreachable/blocked frontiers
  are blacklisted; finishes when no reachable frontiers remain or limits are hit.
- **Relocalize** tab: set x/y/heading (or copy current pose / pick x/y on map) and
  call **Relocalize absolute** (`/cmd/reloc_absolute`) or **Relocalize pose**
  (`/cmd/reloc_pose`), with a stationary-robot check and confirmation warning.
  Relocalization is refused in mapping mode or while a task is active.

### Safety rules enforced in the app

- Motion is always serial and single-axis: `move[distance,0]` or `move[0,angle]`;
  `move[0,0]` stops. `_robot_move` refuses combined or malformed commands.
- **STOP** button and **Space** / **Esc** always cancel navigation/exploration
  and send `move[0,0]`; switching tabs, losing window focus, or closing clears held
  keys and stops. Closing also sends `switch_lidar[off]` / `nav:get_pose[off]`.
- Autonomous start preflight requires: serial + HTTP online, known robot mode
  (navigation `model:1` for waypoints, mapping `model:2` for exploration), a
  calibrated loaded map matching the robot's current map, fresh pose, fresh serial
  front-lidar, LiDAR obstacle stopping enabled, E-stop released, battery > 15%,
  and an explicit operator confirmation. No motion starts without it.
- The follower never combines linear+angular motion, holds stop without fresh
  lidar (aborts after 3 s), stops/replans A* around obstacles below the stop
  distance (max 8 replans per leg), and aborts if the pose does not change for
  10 s while commanded (stall watchdog).
- Save Map requires mapping mode; auto-calibration/relocalization and map
  operations are disabled while a task is active.

### Typical workflows

**Create/update a map manually**

1. Connect HTTP + serial, confirm localization health and E-stop released.
2. **Drive / Map** → **START MAPPING** (robot switches to `model:2`).
3. Drive with arrow keys/buttons (LiDAR stopping active) or use **Explore** for
   autonomous frontier mapping.
4. **SAVE MAP**. The app stops the robot, sends `save_map`, waits for the robot to
   return to navigation mode, then downloads and loads the saved map.
5. **Maps** → **Auto-calibrate (live)** if the map is not calibrated yet; verify
   laser dots line up with walls and health shows GOOD alignment.

**Waypoint navigation**

1. Load/calibrate a map that matches the robot's current map.
2. **Navigate** → enable **Add at map click**, click free-space goals to build the
   active waypoint list; save/load named routes as needed.
3. **Plan preview** to inspect the A* path, then **Start navigation** and confirm.
   Press **STOP**/**Space** at any time.

**Autonomous exploration**

1. Load/calibrate the current map, ensure HTTP + serial are online and health is OK.
2. **Drive / Map** → **START MAPPING**.
3. **Explore** → set limits/refresh and click **Start exploration**; confirm.
4. Watch the live map refresh, lidar overlay, and frontier goals. On finish (or
   **Stop & Save Map**) the map is saved on the robot and downloaded when auto-save
   is enabled.

### Notes / limitations

- Onboard mapping map images are axis-aligned; auto-calibration only fits the
  standard orientation (same as `reeman_remote.py`). Check **Pose in map** and
  **Scan alignment** before trusting a map; the live map may place the current pose
  in an unknown/teal cell if the robot was mapping an unmapped area — recalibrate
  or update the map before autonomous driving.
- Frontier exploration assumes `/reeman/current_map` + `/download/export_map`
  reflect the map being built in mapping mode; test supervised before long runs.
- `/reeman/laser` only provides world-frame points and there is no wheel odometry
  over HTTP. Local windows only; `reeman_slam_studio.py` runs on Windows Python
  with the dependencies in `requirement_slam.txt`.

