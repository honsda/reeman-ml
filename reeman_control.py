#!/usr/bin/env python3
"""Laptop-side control library + CLI for the REEMAN robot over USB-serial.

Protocol taken from the REEMAN 3.0 SDK (reeman-serialport):
  host -> robot : AA 54 <len> <ascii command> <xor>
  robot -> host : AA 54 <len> <ascii reply>   <xor>
  checksum = len XOR every payload byte
The robot also continuously broadcasts telemetry (base_data, core_data,
wheel_status, ...) on the same link; those frames are ignored when waiting
for a command reply.

Examples
--------
    python reeman_control.py                 # interactive control shell
    python reeman_control.py status          # read-only status summary
    python reeman_control.py pose            # current pose
    python reeman_control.py raw "hostname:get"
    python reeman_control.py forward 50      # MOVE ROBOT: forward at 50%
    python reeman_control.py move 0 30       # MOVE ROBOT: spin in place
    python reeman_control.py stop            # stop motion

Python library
--------------
    from reeman_control import ReemanRobot
    bot = ReemanRobot()
    print(bot.hostname())
    print(bot.pose())
    bot.forward(50); time.sleep(1); bot.stop()
    bot.close()
"""

from __future__ import annotations

import argparse
import shlex
import sys
import time
from typing import List, Optional

import serial
from robot_monitor import FrameParser, auto_port, build_frame, decode_payload

TELEMETRY_PREFIXES = (
    "base_data",
    "core_data",
    "current_info",
    "fitness_score",
    "wheel_status",
    "battery_info",
    "check_sensors",
)

MODES = {
    1: "navigation",
    2: "mapping",
    3: "incremental mapping",
}


def is_telemetry(text: str) -> bool:
    return text.startswith(TELEMETRY_PREFIXES)


class ReemanRobot:
    """Direct serial control of a REEMAN robot from a laptop."""

    def __init__(self, port: Optional[str] = None, baud: int = 115200, timeout: float = 1.5):
        self.port = port or auto_port()
        self.baud = baud
        self.timeout = timeout
        self._ser = serial.Serial(self.port, baud, timeout=0.05)
        self._parser = FrameParser()
        self.last_telemetry: dict[str, str] = {}
        self._moved = False

    # ------------------------------------------------------------------ #
    # Low level
    # ------------------------------------------------------------------ #
    def close(self) -> None:
        try:
            if self._ser and self._ser.is_open:
                if self._moved:
                    try:
                        self.stop()
                    except Exception:
                        pass
                self._ser.close()
        finally:
            self._ser = None

    def __enter__(self) -> "ReemanRobot":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def send_frame(self, cmd: str) -> bytes:
        """Send one framed ASCII command and return the raw bytes written."""
        frame = build_frame(cmd)
        self._ser.write(frame)
        self._ser.flush()
        return frame

    def _collect_replies(self, timeout: float, quiet: float = 0.25) -> List[str]:
        replies: List[str] = []
        start = time.time()
        last_reply_at: Optional[float] = None
        while True:
            now = time.time()
            if now - start >= timeout:
                break
            if last_reply_at is not None and now - last_reply_at >= quiet:
                break
            if self._ser.in_waiting:
                data = self._ser.read(self._ser.in_waiting)
                for frame in self._parser.feed(data):
                    text = frame.text
                    if is_telemetry(text):
                        decoded = decode_payload(text)
                        self.last_telemetry[decoded["type"]] = text
                    else:
                        replies.append(text)
                        last_reply_at = time.time()
            else:
                time.sleep(0.01)
        return replies

    def query(self, cmd: str, timeout: Optional[float] = None, quiet: float = 0.25) -> List[str]:
        """Send a command and return non-telemetry reply payloads."""
        if timeout is None:
            timeout = self.timeout
        # Drop stale stream bytes / partial frames so we only catch the reply.
        self._ser.reset_input_buffer()
        self._parser = FrameParser()
        self.send_frame(cmd)
        return self._collect_replies(timeout, quiet)

    def wait_for_telemetry(self, kind: str, timeout: float = 12.0) -> Optional[str]:
        """Wait for the next streamed telemetry message of the given kind."""
        start = time.time()
        while time.time() - start < timeout:
            if self._ser.in_waiting:
                data = self._ser.read(self._ser.in_waiting)
                for frame in self._parser.feed(data):
                    text = frame.text
                    decoded = decode_payload(text)
                    self.last_telemetry[decoded["type"]] = text
                    if decoded["type"] == kind:
                        return text
            else:
                time.sleep(0.01)
        return self.last_telemetry.get(kind)

    # ------------------------------------------------------------------ #
    # Status / queries (read-only)
    # ------------------------------------------------------------------ #
    def hostname(self) -> List[str]:
        return self.query("hostname:get")

    def model(self) -> List[str]:
        return self.query("model:request")

    def ip_info(self) -> List[str]:
        return self.query("ip:request")

    def pose(self) -> List[str]:
        return self.query("nav:get_pose")

    def current_map(self) -> List[str]:
        return self.query("nav:current_map")

    def dynamic(self) -> List[str]:
        return self.query("update_dynamic")

    def nearest(self) -> List[str]:
        return self.query("get_nearest")

    def battery(self, timeout: float = 12.0) -> Optional[str]:
        return self.wait_for_telemetry("battery_info", timeout)

    def status(self) -> dict:
        """Run the standard read-only queries and return a dict of replies."""
        result = {
            "hostname": self.hostname(),
            "model": self.model(),
            "ip": self.ip_info(),
            "pose": self.pose(),
            "map": self.current_map(),
            "dynamic": self.dynamic(),
        }
        return result

    # ------------------------------------------------------------------ #
    # Settings
    # ------------------------------------------------------------------ #
    def heartbeat(self) -> None:
        self.send_frame("keep_connect")

    def set_max_vel(self, speed: float) -> None:
        speed = max(0.3, min(1.0, float(speed)))
        self.send_frame(f"max_vel[{speed}]")

    def set_stop_time(self, seconds: int) -> None:
        seconds = max(1, min(10, int(seconds)))
        self.send_frame(f"set_stop_time[{seconds}]")

    def set_tolerance(self, open_: bool) -> None:
        self.send_frame(f"set_tolerance[{1 if open_ else 0}]")

    def set_mode(self, mode: str) -> None:
        mode = mode.lower()
        if mode in ("navi", "navigation"):
            self.send_frame("model:navi")
        elif mode in ("mapping", "map"):
            self.send_frame("model:mapping")
        elif mode in ("remap", "incremental"):
            self.send_frame("model:remap")
        else:
            raise ValueError("mode must be navi, mapping, or remap")

    # ------------------------------------------------------------------ #
    # Motion (moves the physical robot!)
    # ------------------------------------------------------------------ #
    def move(self, linear: float, angular: float) -> None:
        """Raw move command: move[linear, angular], each in [-100, 100]."""
        linear = max(-100, min(100, linear))
        angular = max(-100, min(100, angular))
        self._moved = True
        self.send_frame(f"move[{linear},{angular}]")

    def forward(self, speed: float = 100) -> None:
        speed = max(1, min(100, float(speed)))
        self._moved = True
        self.send_frame(f"move[{speed},0]")

    def backward(self, speed: float = 100) -> None:
        speed = max(1, min(100, float(speed)))
        self._moved = True
        self.send_frame(f"move[-{speed},0]")

    def turn(self, rate: float) -> None:
        """Spin in place; positive/negative direction, magnitude 1-100."""
        rate = max(-100, min(100, rate))
        self._moved = True
        self.send_frame(f"move[0,{rate}]")

    def stop(self) -> None:
        self._moved = False
        self.send_frame("move[0,0]")

    # ------------------------------------------------------------------ #
    # Navigation (moves the physical robot!)
    # ------------------------------------------------------------------ #
    def nav_to_point(self, point: str) -> None:
        self._moved = True
        self.send_frame(f"nav_point[{point}]")

    def nav_to_coords(self, x: float, y: float, radian: float) -> None:
        self._moved = True
        self.send_frame(f"goal:nav[{x},{y},{radian}]")

    def pause_nav(self) -> None:
        self.send_frame("nav_pause")

    def resume_nav(self) -> None:
        self.send_frame("nav_resume")

    def cancel_nav(self) -> None:
        self._moved = False
        self.send_frame("nav_cancel")

    def reloc_coords(self, x: float, y: float, radian: float) -> None:
        self.send_frame(f"nav:reloc[{x},{y},{radian}]")

    def reloc_name(self, point: str) -> None:
        self.send_frame(f"nav:reloc_name[{point}]")

    def dock_start(self) -> None:
        self._moved = True
        self.send_frame("dock:start")

    def dock_stop(self) -> None:
        self._moved = False
        self.send_frame("dock:stop")


# --------------------------------------------------------------------------- #
# Interactive shell / CLI
# --------------------------------------------------------------------------- #
def _join(replies: Optional[List[str]]) -> str:
    if not replies:
        return "(no reply)"
    return "; ".join(replies)


def _describe_model(replies: List[str]) -> str:
    for r in replies:
        if r.startswith("model:"):
            try:
                n = int(r.split(":", 1)[1])
                return f"{r} ({MODES.get(n, 'unknown')})"
            except ValueError:
                pass
    return _join(replies)


SHELL_HELP = """\
Read-only commands:
  status                 query hostname, model, ip, pose, map, speed
  hostname               robot hostname
  model                  navigation mode
  ip                     robot wifi + ip
  pose                   current pose [x, y, radian]
  map                    current map name
  speed                  current max speed / stop time / global path setting
  battery                wait for next streamed battery_info frame
  query <cmd>            send any raw SDK command and print replies
  raw <cmd>              alias of query
Motion commands (THE ROBOT WILL MOVE):
  forward [speed]        move forward, speed 1-100 (default 100)
  backward [speed]       move backward, speed 1-100
  turn <rate>            spin in place, rate -100..100
  move <lin> <ang>       raw move[lin,ang], each -100..100
  stop                   move[0,0]
Navigation commands (THE ROBOT WILL MOVE):
  goto <point>           nav_point[point]
  goto-xy <x> <y> <rad>  goal:nav[x,y,rad]
  pause | resume | cancel
  dock | undock
  reloc <x> <y> <rad>    relocalize by coordinates
  reloc-name <point>     relocalize by point name
Settings / other:
  setspeed <0.3-1.0>     set max navigation speed
  mode <navi|mapping|remap>
  tolerance <on|off>     temporary docking tolerance switch
  heartbeat              keep_connect
  help | exit | quit
"""


def _print_replies(replies: List[str]) -> None:
    print(_join(replies))


def execute_command(bot: ReemanRobot, line: str) -> bool:
    """Run one shell command. Returns False to exit the shell."""
    try:
        parts = shlex.split(line, posix=False)
    except ValueError as exc:
        print(f"parse error: {exc}")
        return True
    if not parts:
        return True
    args = [p.strip('"') for p in parts]
    cmd, rest = args[0].lower(), args[1:]

    def need(n: int) -> bool:
        if len(rest) < n:
            print(f"usage: {cmd} needs at least {n} argument(s)")
            return False
        return True

    try:
        if cmd in ("help", "?"):
            print(SHELL_HELP)
        elif cmd in ("exit", "quit", "q"):
            return False
        elif cmd == "status":
            res = bot.status()
            print(f"hostname : {_join(res['hostname'])}")
            print(f"model    : {_describe_model(res['model'])}")
            print(f"ip       : {_join(res['ip'])}")
            print(f"pose     : {_join(res['pose'])}")
            print(f"map      : {_join(res['map'])}")
            print(f"speed    : {_join(res['dynamic'])}")
        elif cmd == "hostname":
            _print_replies(bot.hostname())
        elif cmd == "model":
            print(_describe_model(bot.model()))
        elif cmd == "ip":
            _print_replies(bot.ip_info())
        elif cmd == "pose":
            _print_replies(bot.pose())
        elif cmd == "map":
            _print_replies(bot.current_map())
        elif cmd == "speed":
            _print_replies(bot.dynamic())
        elif cmd == "battery":
            print(bot.battery() or "(no battery_info received)")
        elif cmd in ("query", "raw"):
            if need(1):
                command = " ".join(rest)
                print(f"SENT: {command}")
                _print_replies(bot.query(command))
        elif cmd == "heartbeat":
            bot.heartbeat()
            print("SENT: keep_connect")
        # ---------------- motion ----------------
        elif cmd == "forward":
            bot.forward(float(rest[0]) if rest else 100)
            print("SENT: forward")
        elif cmd == "backward":
            bot.backward(float(rest[0]) if rest else 100)
            print("SENT: backward")
        elif cmd == "turn":
            if need(1):
                bot.turn(float(rest[0]))
                print(f"SENT: turn {rest[0]}")
        elif cmd == "move":
            if need(2):
                bot.move(float(rest[0]), float(rest[1]))
                print(f"SENT: move[{rest[0]},{rest[1]}]")
        elif cmd == "stop":
            bot.stop()
            print("SENT: move[0,0]")
        # ---------------- navigation ----------------
        elif cmd == "goto":
            if need(1):
                bot.nav_to_point(rest[0])
                print(f"SENT: nav_point[{rest[0]}]")
        elif cmd in ("goto-xy", "nav"):
            if need(3):
                bot.nav_to_coords(float(rest[0]), float(rest[1]), float(rest[2]))
                print(f"SENT: goal:nav[{rest[0]},{rest[1]},{rest[2]}]")
        elif cmd == "pause":
            bot.pause_nav()
            print("SENT: nav_pause")
        elif cmd == "resume":
            bot.resume_nav()
            print("SENT: nav_resume")
        elif cmd == "cancel":
            bot.cancel_nav()
            print("SENT: nav_cancel")
        elif cmd == "dock":
            bot.dock_start()
            print("SENT: dock:start")
        elif cmd == "undock":
            bot.dock_stop()
            print("SENT: dock:stop")
        elif cmd == "reloc":
            if need(3):
                bot.reloc_coords(float(rest[0]), float(rest[1]), float(rest[2]))
                print(f"SENT: nav:reloc[{rest[0]},{rest[1]},{rest[2]}]")
        elif cmd == "reloc-name":
            if need(1):
                bot.reloc_name(rest[0])
                print(f"SENT: nav:reloc_name[{rest[0]}]")
        # ---------------- settings ----------------
        elif cmd == "setspeed":
            if need(1):
                bot.set_max_vel(float(rest[0]))
                print(f"SENT: max_vel[{rest[0]}]")
        elif cmd == "mode":
            if need(1):
                bot.set_mode(rest[0])
                print(f"SENT: model:{rest[0]}")
        elif cmd == "tolerance":
            if need(1):
                on = rest[0].lower() in ("1", "on", "true", "yes")
                bot.set_tolerance(on)
                print(f"SENT: set_tolerance[{1 if on else 0}]")
        elif cmd == "stoptime":
            if need(1):
                bot.set_stop_time(int(rest[0]))
                print(f"SENT: set_stop_time[{rest[0]}]")
        else:
            print(f"unknown command: {cmd} (type 'help')")
    except ValueError as exc:
        print(f"error: {exc}")
    return True


def interactive_shell(bot: ReemanRobot) -> int:
    print(f"REEMAN control shell on {bot.port} @ {bot.baud} baud")
    print("Read-only commands are safe. Motion/navigation commands MOVE the robot.")
    print("Type 'help' for commands, 'exit' to quit.\n")
    while True:
        try:
            line = input("reeman> ")
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if not execute_command(bot, line):
            break
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Control a REEMAN robot from the laptop over USB-serial (SDK protocol)"
    )
    ap.add_argument("--port", help="serial port (default: auto-detect, falls back to COM16)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--timeout", type=float, default=1.5, help="reply timeout in seconds")
    ap.add_argument("command", nargs=argparse.REMAINDER, help="shell command to run once")
    args = ap.parse_args()

    try:
        bot = ReemanRobot(port=args.port, baud=args.baud, timeout=args.timeout)
    except Exception as exc:
        print(f"Could not open serial port: {exc}", file=sys.stderr)
        return 1

    try:
        if args.command:
            ok = execute_command(bot, " ".join(args.command))
            return 0 if ok else 0
        return interactive_shell(bot)
    except KeyboardInterrupt:
        try:
            bot.stop()
            print("\nStopped (move[0,0]).")
        except Exception:
            pass
        return 130
    finally:
        bot.close()


if __name__ == "__main__":
    raise SystemExit(main())
