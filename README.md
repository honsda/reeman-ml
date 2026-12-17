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
python reeman_remote.py --host 10.7.101.254   # robot IP for the map viewer
python reeman_remote.py --dry-run        # preview UI without serial/robot movement
```

Because each `move[...]` frame is only one timed motion step on the robot, the
controller continuously re-sends the current velocity command at `--rate` Hz
(default 10 Hz) for as long as an arrow key is held, and sends `move[0,0]` the
moment the key is released. Motion is immediate (no easing/ramp).

**Diagonal (Up/Down + Left/Right):** the robot's serial protocol defines
`move[distance,angle]` as either a straight move OR a turn (one of the two must
be 0; the robot cannot walk a true arc, and `move[30,30]` is ignored). So the
controller emits a combined diagonal as strictly alternating `move[linear,0]` and
`move[0,angular]` frames at twice the rate (one every half period, 20 Hz at
`--rate 10`), producing a forward+turning staircase arc while the keys are held,
and stops immediately on release. The command line shows
`diagonal (alternating move[30,0] / move[0,30])  (10 Hz interleaved)`.

Controls:
- **Up / Down**: drive forward / backward while held (continuous stream, release = stop)
- **Left / Right**: turn while held; combinations like Up+Left drive and turn
- **Space**: emergency stop (or click the big STOP button)
- **+ / -**: adjust speed 1-100 (default 35)
- **T**: invert left/right turn direction if the robot turns the opposite way
- **START MAPPING / SAVE MAP** buttons: switch to mapping mode and save the map
- **Esc**: stop and quit

### Lidar obstacle stop
On startup the controller sends `switch_lidar[on]` and reads the robot's
`laser[<meters>]` front-distance frames (about 1.5 Hz). The front distance is
shown in the telemetry panel and in a banner at the top of the window. If it
drops below `--obstacle-distance` (default 0.8 m), **straight-ahead** forward
motion is blocked immediately, `move[0,0]` is streamed continuously while the
forward key stays held (so the robot stops even if you keep pressing), and the top
banner turns red with **OBSTACLE AHEAD - FORWARD BLOCKED**. Reversing, turning in
place, and **diagonal forward+turn (e.g. ↑+← / ↑+→)** remain available so you can
steer away from the obstacle. The controller resumes straight forward motion once
the path is clear again. Lidar reporting is switched off (`switch_lidar[off]`) on
exit.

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

The window shows pose (streamed at 4 Hz via `nav:get_pose[on]`), hostname, mode,
network, lidar front distance, battery, wheel status, current info, sensors, and
fitness score. Losing window focus while keys are held automatically sends
`move[0,0]`, and closing the window stops the robot and restores
`nav:get_pose[off]` and `switch_lidar[off]`.
