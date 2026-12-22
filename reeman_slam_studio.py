#!/usr/bin/env python3
"""
REEMAN SLAM Studio
Complete desktop application for the REEMAN 3.0 robot's BUILT-IN mapping / SLAM system.

This application does not implement a new SLAM backend. It provides a full
onboard-SLAM workflow on top of the robot's HTTP + serial APIs:

- live active map (PNG exported from the robot's onboard SLAM),
- world-frame LiDAR points from /reeman/laser,
- robot pose from /reeman/pose (+ serial pose stream when available),
- observed robot trajectory,
- map download / import / apply / rename / trash / save,
- calibration (manual + automatic pose/laser fit),
- relocalization (/cmd/reloc_absolute and /cmd/reloc_pose),
- localization health monitoring (pose/laser freshness, pose jumps,
  scan-to-wall alignment, robot-in-free-space, battery, E-stop),
- serial teleoperation with LiDAR obstacle stopping,
- manual mapping mode (START MAPPING / SAVE MAP),
- persistent waypoint routes and A* waypoint navigation over serial,
- autonomous frontier exploration of the robot's onboard map.

Motion is ALWAYS serial-only and single-axis: the app never sends linear and
angular motion in one ``move[...]`` command. STOP / Space is always available
and cancels navigation / exploration.

Run:
    python reeman_slam_studio.py
    python reeman_slam_studio.py --host 10.7.101.254 --port COM16
    python reeman_slam_studio.py --no-connect          # start offline
"""

from __future__ import annotations

import argparse
import json
import math
import os
import queue
import re
import sys
import threading
import time
from pathlib import Path
from typing import Optional

import numpy as np
import requests
from PIL import Image

from PySide6 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg
from pyqtgraph.exporters import ImageExporter

try:
    import serial
    from serial.tools import list_ports
    from robot_monitor import FrameParser, auto_port, build_frame
    SERIAL_IMPORT_ERROR = ""
except Exception as exc:  # pragma: no cover - only if pyserial is missing
    serial = None
    list_ports = None
    FrameParser = None
    build_frame = None
    auto_port = lambda: "COM16"  # noqa: E731
    SERIAL_IMPORT_ERROR = str(exc)

try:
    from reeman_nav import NavMap, path_length, pick_lookahead
except Exception as exc:  # pragma: no cover
    NavMap = None
    path_length = None
    pick_lookahead = None
    NAV_IMPORT_ERROR = str(exc)
else:
    NAV_IMPORT_ERROR = ""


DEFAULT_HOST = "10.7.101.254"
MAP_DIR = Path(__file__).resolve().parent / "maps"

# Colour palette (matches reeman_remote.py)
BG = "#0f172a"
BG_DEEP = "#0b1220"
PANEL = "#1e293b"
TILE = "#334155"
TEXT = "#f8fafc"
MUTED = "#94a3b8"
ACCENT = "#22c55e"
DANGER = "#ef4444"
INFO = "#38bdf8"
WARN = "#f59e0b"
LEVEL_COLORS = {
    "ok": ACCENT,
    "info": INFO,
    "warn": WARN,
    "danger": DANGER,
    "muted": MUTED,
}

DEFAULT_SPEED = 35
DEFAULT_OBSTACLE_DISTANCE = 0.8
DEFAULT_ROBOT_RADIUS = 0.25
DEFAULT_LOOKAHEAD = 0.35
# The robot cannot drive diagonally: turns and forward steps are separate
# commands. It therefore does not need to be perfectly aligned before taking a
# forward step - a moderate cone is enough, and the pure-pursuit lookahead plus
# A* replanning keeps it on the corridor.
DEFAULT_HEADING_TOLERANCE_DEG = 35.0
DEFAULT_MIN_FRONTIER_CELLS = 6
DEFAULT_MAP_REFRESH_S = 2.0
DEFAULT_EXPLORE_MINUTES = 5.0
SEND_RATE_HZ = 10.0
SEND_PERIOD = 1.0 / SEND_RATE_HZ

_POSE_RE = re.compile(
    r"^nav:(?:time_)?pose\[([+-]?\d+(?:\.\d+)?),([+-]?\d+(?:\.\d+)?),([+-]?\d+(?:\.\d+)?)"
)
_MODEL_RE = re.compile(r"^model:(\d+)$")
_LASER_RE = re.compile(r"^laser\[([+-]?\d+(?:\.\d+)?)\]")

MODES = {1: "navigation", 2: "mapping", 3: "incremental mapping"}


def wrap_angle(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def normalize_host(text: str) -> str:
    host = (text or "").strip()
    if host.startswith("http://"):
        host = host[7:]
    elif host.startswith("https://"):
        host = host[8:]
    host = host.split("/")[0].strip()
    return host or DEFAULT_HOST


def safe_stem(text: str) -> str:
    stem = re.sub(r"[^A-Za-z0-9_.-]+", "_", str(text or ""))[:80]
    return stem or "map"


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def compute_teleop_command(pressed, speed: float, invert_turn: bool) -> tuple[float, float]:
    """Return (linear, angular) for teleop keys. Never both non-zero."""
    up = "Up" in pressed
    down = "Down" in pressed
    left = "Left" in pressed
    right = "Right" in pressed
    linear = 0.0
    if up and not down:
        linear = speed
    elif down and not up:
        linear = -speed
    turn_dir = 0
    if left and not right:
        turn_dir = 1
    elif right and not left:
        turn_dir = -1
    if invert_turn:
        turn_dir = -turn_dir
    angular = turn_dir * speed
    if linear != 0:
        angular = 0.0
    return linear, angular


def _json_or_text(resp: requests.Response):
    try:
        return resp.json()
    except ValueError:
        return resp.text


# --------------------------------------------------------------------------- #
# Robot HTTP API client
# --------------------------------------------------------------------------- #
class RobotClient:
    """Thin wrapper around the REEMAN SLAM web API."""

    def __init__(self, host: str = DEFAULT_HOST, timeout: float = 4.0):
        self.host = normalize_host(host)
        self.base = f"http://{self.host}"
        self.timeout = float(timeout)
        self.session = requests.Session()

    def close(self) -> None:
        try:
            self.session.close()
        except Exception:
            pass

    def _get(self, path: str, timeout: Optional[float] = None):
        r = self.session.get(self.base + path, timeout=timeout or self.timeout)
        r.raise_for_status()
        return _json_or_text(r)

    def _post(self, path: str, body=None, timeout: Optional[float] = None):
        r = self.session.post(
            self.base + path,
            json=body if body is not None else {},
            timeout=timeout or self.timeout,
        )
        r.raise_for_status()
        return _json_or_text(r)

    # ---- read-only sensors ----
    def get_pose(self) -> tuple[float, float, float]:
        p = self._get("/reeman/pose")
        return float(p["x"]), float(p["y"]), float(p.get("theta", 0.0))

    def get_laser(self) -> np.ndarray:
        j = self._get("/reeman/laser")
        coords = j.get("coordinates") if isinstance(j, dict) else None
        if not coords:
            return np.zeros((0, 2), dtype=np.float64)
        arr = np.asarray(coords, dtype=np.float64)
        if arr.ndim != 2 or arr.shape[1] < 2:
            return np.zeros((0, 2), dtype=np.float64)
        return arr[:, :2]

    def get_battery(self) -> dict:
        return self._get("/reeman/base_encode")

    def get_speed(self) -> dict:
        return self._get("/reeman/speed")

    def get_current_map(self) -> dict:
        return self._get("/reeman/current_map")

    def get_map_list(self) -> list[dict]:
        try:
            data = self._get("/reeman/map_list", timeout=8)
        except Exception:
            data = self._get("/robot/history_map", timeout=8)
        if isinstance(data, dict):
            data = data.get("maps") or data.get("data") or data.get("list") or []
        out: list[dict] = []
        if isinstance(data, list):
            for m in data:
                if isinstance(m, dict) and m.get("name"):
                    out.append({
                        "name": str(m.get("name")),
                        "alias": str(m.get("alias") or ""),
                    })
                elif isinstance(m, str) and m:
                    out.append({"name": m, "alias": ""})
        return out

    # ---- map management ----
    def export_map(self, name: str, timeout: float = 35.0) -> bytes:
        r = self.session.post(
            self.base + "/download/export_map",
            json={"name": str(name)},
            timeout=timeout,
        )
        r.raise_for_status()
        data = r.content
        if not data.startswith(b"\x89PNG\r\n\x1a\n"):
            raise RuntimeError("exported map is not a PNG image")
        return data

    def import_map(self, path: str) -> object:
        with open(path, "rb") as fh:
            r = self.session.post(
                self.base + "/upload/import_map",
                files={"file": (os.path.basename(path), fh, "image/png")},
                timeout=60.0,
            )
        r.raise_for_status()
        return _json_or_text(r)

    def apply_map(self, name: str):
        return self._post("/cmd/apply_map", {"name": str(name)}, timeout=25.0)

    def rename_map(self, name: str, alias: str):
        return self._post("/cmd/rename_map", {"name": str(name), "alias": str(alias)})

    def trash_map(self, name: str):
        return self._post("/cmd/trash_map", {"name": str(name)}, timeout=20.0)

    def save_map(self):
        return self._post("/cmd/save_map", {})

    def set_mode(self, mode: int):
        return self._post("/cmd/set_mode", {"mode": int(mode)})

    # ---- relocalization ----
    def reloc_absolute(self, x: float, y: float, theta: float):
        return self._post("/cmd/reloc_absolute", {
            "x": float(x), "y": float(y), "theta": float(theta),
        }, timeout=15.0)

    def reloc_pose(self, x: float, y: float, theta: float):
        return self._post("/cmd/reloc_pose", {
            "x": float(x), "y": float(y), "theta": float(theta),
        }, timeout=15.0)


# --------------------------------------------------------------------------- #
# Serial link (motion + telemetry)
# --------------------------------------------------------------------------- #
class SerialLink:
    """Threaded serial link; frames are pushed as ('frame', text) to queue."""

    def __init__(self):
        self.queue: "queue.Queue[tuple]" = queue.Queue()
        self.port: Optional[str] = None
        self.sent: list[str] = []
        self._ser = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._lock = threading.Lock()
        self._parser = FrameParser() if FrameParser is not None else None

    @property
    def connected(self) -> bool:
        try:
            return self._ser is not None and bool(self._ser.is_open)
        except Exception:
            return False

    def connect(self, port: Optional[str] = None, baud: int = 115200) -> str:
        if serial is None or build_frame is None or FrameParser is None:
            raise RuntimeError(
                "pyserial / robot_monitor not available: "
                + (SERIAL_IMPORT_ERROR or "install pyserial")
            )
        if self.connected:
            self.close()
        target = port or auto_port()
        self._ser = serial.Serial(target, baud, timeout=0.05)
        self.port = target
        self._parser = FrameParser()
        self._running = True
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        return target

    def _reader(self) -> None:
        assert self._ser is not None
        while self._running:
            try:
                data = self._ser.read(4096)
            except Exception as exc:
                self.queue.put(("error", str(exc)))
                break
            if not data:
                continue
            try:
                frames = self._parser.feed(data) if self._parser is not None else []
            except Exception:
                frames = []
            for frame in frames:
                self.queue.put(("frame", frame.text))

    def send(self, cmd: str) -> bool:
        self.sent.append(cmd)
        if len(self.sent) > 300:
            del self.sent[:100]
        if not self.connected:
            return False
        try:
            with self._lock:
                self._ser.write(build_frame(cmd))
                self._ser.flush()
            return True
        except Exception as exc:
            self.queue.put(("error", str(exc)))
            return False

    def close(self) -> None:
        self._running = False
        t = self._thread
        if t is not None:
            try:
                t.join(timeout=1.0)
            except Exception:
                pass
        self._thread = None
        if self._ser is not None:
            try:
                if self._ser.is_open:
                    self._ser.close()
            except Exception:
                pass
        self._ser = None


# --------------------------------------------------------------------------- #
# Local map store + route persistence
# --------------------------------------------------------------------------- #
class MapStore:
    """Local maps under ./maps plus a catalog of robot map id -> alias."""

    def __init__(self, map_dir: Path = MAP_DIR):
        self.dir = Path(map_dir)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.catalog_path = self.dir / "catalog.json"
        self.catalog: dict = {}
        try:
            data = json.loads(self.catalog_path.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                self.catalog = data
        except Exception:
            self.catalog = {}

    def _save_catalog(self) -> None:
        try:
            self.catalog_path.write_text(
                json.dumps(self.catalog, indent=2), encoding="utf-8"
            )
        except OSError:
            pass

    def path_for(self, map_id: str) -> Path:
        return self.dir / (safe_stem(map_id) + ".png")

    def save_map(self, map_id: str, data: bytes, alias: str = "") -> Path:
        path = self.path_for(map_id)
        path.write_bytes(data)
        stem = path.stem
        old = self.catalog.get(stem, {}) if isinstance(self.catalog.get(stem), dict) else {}
        self.catalog[stem] = {
            "name": str(map_id),
            "alias": str(alias) if alias else str(old.get("alias", "") or ""),
            "saved_at": time.time(),
        }
        self._save_catalog()
        return path

    def alias_for(self, stem: str) -> str:
        info = self.catalog.get(stem)
        return str(info.get("alias", "")) if isinstance(info, dict) else ""

    def name_for(self, stem: str) -> str:
        info = self.catalog.get(stem)
        if isinstance(info, dict) and info.get("name"):
            return str(info["name"])
        return stem

    def set_alias(self, stem: str, alias: str) -> None:
        info = self.catalog.get(stem)
        if not isinstance(info, dict):
            info = {"name": stem}
        info["alias"] = str(alias or "")
        info.setdefault("name", stem)
        self.catalog[stem] = info
        self._save_catalog()

    def local_maps(self) -> list[dict]:
        out: list[dict] = []
        try:
            paths = sorted(
                self.dir.glob("*.png"),
                key=lambda p: p.stat().st_mtime,
                reverse=True,
            )
        except OSError:
            paths = []
        for p in paths:
            try:
                mtime = p.stat().st_mtime
            except OSError:
                mtime = 0.0
            stem = p.stem
            out.append({
                "stem": stem,
                "path": p,
                "alias": self.alias_for(stem),
                "name": self.name_for(stem),
                "mtime": mtime,
            })
        return out

    def display_name(self, stem: str) -> str:
        alias = self.alias_for(stem)
        if alias and alias != stem:
            return f"{alias}  [{stem}]"
        return stem

    def match_current(self, stem: str, current_name: str, current_alias: str) -> bool:
        """True if local map file stem belongs to the robot's current map."""
        if not current_name and not current_alias:
            return False
        if current_name and stem == current_name:
            return True
        if current_alias and stem == current_alias:
            return True
        info = self.catalog.get(stem)
        if isinstance(info, dict):
            name = str(info.get("name") or "")
            alias = str(info.get("alias") or "")
            if current_name and name and name == current_name:
                return True
            if current_alias and alias and alias == current_alias:
                return True
            if current_name and alias and alias == current_name:
                return True
            if current_alias and name and name == current_alias:
                return True
        return False

    def update_alias_for_map_id(self, map_id: str, alias: str) -> None:
        for stem, info in list(self.catalog.items()):
            if stem == map_id:
                self.set_alias(stem, alias)
            elif isinstance(info, dict) and info.get("name") == map_id:
                self.set_alias(stem, alias)


def routes_path_for(map_path: Path) -> Path:
    return Path(map_path).with_suffix(".routes.json")


def _clean_points(points) -> list[dict]:
    out: list[dict] = []
    if not isinstance(points, list):
        return out
    for pt in points:
        if not isinstance(pt, dict):
            continue
        try:
            x = float(pt["x"])
            y = float(pt["y"])
        except (KeyError, TypeError, ValueError):
            continue
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        out.append({"name": str(pt.get("name") or f"P{len(out) + 1}"), "x": x, "y": y})
    return out


def load_routes(map_path: Path) -> dict:
    result = {"active": [], "routes": {}}
    try:
        data = json.loads(routes_path_for(map_path).read_text(encoding="utf-8"))
    except Exception:
        return result
    if not isinstance(data, dict):
        return result
    result["active"] = _clean_points(data.get("active"))
    routes = data.get("routes")
    if isinstance(routes, dict):
        for rname, pts in routes.items():
            if not isinstance(rname, str) or not rname.strip():
                continue
            cleaned = _clean_points(pts)
            if cleaned:
                result["routes"][rname.strip()] = cleaned
    return result


def save_routes(map_path: Path, data: dict) -> None:
    try:
        routes_path_for(map_path).write_text(
            json.dumps(data, indent=2), encoding="utf-8"
        )
    except OSError:
        pass


# --------------------------------------------------------------------------- #
# Serial-only waypoint / frontier follower
# --------------------------------------------------------------------------- #
class Navigator:
    """Follower for waypoint navigation and autonomous frontier exploration.

    Motion primitives (identical to reeman_remote.py):
      * turn:    move[0,<deg>]
      * forward: move[<mm>,0]
      * stop:    move[0,0]
    Never sends combined linear+angular motion. Includes pose stall watchdog,
    fresh-lidar requirement, lidar obstacle stopping with A* replanning, and
    explicit stop/finish handling.
    """

    def __init__(self, *, send_move, send_stop, get_pose, get_lidar, get_map,
                 set_status, set_path, on_state_change, get_scan=None):
        self.send_move = send_move
        self.send_stop = send_stop
        self.get_pose = get_pose
        self.get_lidar = get_lidar
        self.get_map = get_map
        self.set_status = set_status
        self.set_path = set_path
        self.on_state_change = on_state_change
        self.get_scan = get_scan

        self.active = False
        self.mode: Optional[str] = None
        self.nodes: list[tuple[float, float]] = []
        self.goal_idx = 0
        self.path: list[tuple[float, float]] = []
        self.goal: Optional[tuple[float, float]] = None

        self.robot_radius = DEFAULT_ROBOT_RADIUS
        self.lookahead = DEFAULT_LOOKAHEAD
        self.heading_tolerance_deg = DEFAULT_HEADING_TOLERANCE_DEG
        self.lidar_enabled = True
        self.obstacle_distance = DEFAULT_OBSTACLE_DISTANCE
        self.invert_turn = False

        self.explore_min_cells = DEFAULT_MIN_FRONTIER_CELLS
        self.explore_minutes = DEFAULT_EXPLORE_MINUTES
        self.explore_deadline = 0.0
        self.explore_tried: list[tuple[float, float]] = []
        self.explore_goal_count = 0
        self.explore_fail = 0
        self.explore_max_goals = 0

        self._last_status = ""
        self._reset_runtime()

    # ---- setup / teardown ---- #
    def _status(self, text: str, level: str = "info") -> None:
        self._last_status = text
        try:
            self.set_status(text, level)
        except Exception:
            pass

    def _reset_runtime(self) -> None:
        now = time.time()
        self.last_pose = None
        self.last_pose_change_ts = now
        self.cmd_until = 0.0
        self.cmd_sent = 0.0
        self.wait_until = 0.0
        self.move_done_ts = 0.0
        self.replans = 0
        self.temp_obs: list[tuple[float, float]] = []
        self._replan_origin: Optional[tuple[float, float]] = None
        self._avoid_start_pose: Optional[tuple[float, float]] = None
        self.lidar_stale_since = 0.0
        self._pending_replan = False
        self._wait_map_since = 0.0

    def start_navigation(self, nodes) -> tuple[bool, str]:
        clean: list[tuple[float, float]] = []
        for n in nodes:
            if isinstance(n, dict):
                clean.append((float(n["x"]), float(n["y"])))
            else:
                clean.append((float(n[0]), float(n[1])))
        if not clean:
            return False, "Add at least one waypoint first."
        map_ = self.get_map()
        if map_ is None or not getattr(map_, "calibrated", False):
            return False, "Load and calibrate a map first."
        pose = self.get_pose()
        if pose is None:
            return False, "No robot pose available."
        now = time.time()
        self.mode = "nav"
        self.nodes = clean
        self.goal_idx = 0
        self.goal = None
        self.active = True
        self._reset_runtime()
        leg = self._plan_leg(pose)
        if leg is None:
            self.active = False
            self.mode = None
            self._reset_runtime()
            return False, "No A* path from the robot's current position to waypoint 1."
        self.path = leg
        self.set_path(leg)
        self.on_state_change(True, "nav", "started")
        self._status(
            f"Navigating to waypoint 1/{len(self.nodes)} "
            f"({path_length(leg):.2f} m leg)... Press STOP or Space to cancel.",
            "info",
        )
        return True, ""

    def start_exploration(self, min_cells: int, minutes: float,
                          max_goals: int = 0) -> tuple[bool, str]:
        map_ = self.get_map()
        if map_ is None or not getattr(map_, "calibrated", False):
            return False, "Load and calibrate a map first."
        pose = self.get_pose()
        if pose is None:
            return False, "No robot pose available."
        now = time.time()
        self.mode = "explore"
        self.nodes = []
        self.goal_idx = 0
        self.goal = None
        self.path = []
        self.active = True
        self.explore_min_cells = max(1, int(min_cells))
        self.explore_minutes = max(0.1, float(minutes))
        self.explore_max_goals = max(0, int(max_goals))
        self.explore_deadline = now + self.explore_minutes * 60.0
        self.explore_tried = []
        self.explore_goal_count = 0
        self.explore_fail = 0
        self._reset_runtime()
        self.on_state_change(True, "explore", "started")
        self._explore_pick_goal(pose, now)
        if self.active:
            return True, ""
        msg = self._last_status or "No reachable frontiers found."
        self.mode = None
        return False, msg

    def stop(self, msg: str = "Task stopped.", level: str = "warn") -> None:
        was = self.active
        ended = self.mode
        self.active = False
        self.mode = None
        self.path = []
        self.nodes = []
        self.goal = None
        self.temp_obs = []
        self.goal_idx = 0
        try:
            self.set_path([])
        except Exception:
            pass
        try:
            self.send_stop()
        except Exception:
            pass
        self._reset_runtime()
        if was:
            try:
                self.on_state_change(False, ended, "stopped")
            except Exception:
                pass
        self._status(msg, level)

    def _finish(self, msg: str, level: str = "ok") -> None:
        ended = self.mode
        self.active = False
        self.mode = None
        self.path = []
        self.nodes = []
        self.goal = None
        self.temp_obs = []
        self.goal_idx = 0
        try:
            self.set_path([])
        except Exception:
            pass
        try:
            self.send_stop()
        except Exception:
            pass
        self._reset_runtime()
        try:
            self.on_state_change(False, ended, "finished")
        except Exception:
            pass
        self._status(msg, level)

    # ---- external events ---- #
    def note_move_done(self, ts: float) -> None:
        self.move_done_ts = ts

    def note_map_changed(self) -> None:
        if not self.active:
            return
        self._pending_replan = True
        self.path = []
        try:
            self.set_path([])
        except Exception:
            pass

    # ---- main tick ---- #
    def tick(self, now: Optional[float] = None) -> None:
        if not self.active:
            return
        now = time.time() if now is None else float(now)
        try:
            self._step(now)
        except Exception as exc:
            self.stop(f"Task error: {type(exc).__name__}: {exc}", "danger")

    def _step(self, now: float) -> None:
        map_ = self.get_map()
        if map_ is None or not getattr(map_, "calibrated", False):
            self.send_stop()
            if self.mode == "explore":
                if self._wait_map_since == 0.0:
                    self._wait_map_since = now
                self._status("Waiting for a calibrated map...", "warn")
                if now - self._wait_map_since > 15.0:
                    self.stop("Map is not calibrated - exploration stopped.", "danger")
            else:
                self.stop("Map is no longer calibrated - stopped.", "danger")
            return
        self._wait_map_since = 0.0

        pose = self.get_pose()
        if pose is None:
            self.stop("Lost robot pose - stopped for safety.", "danger")
            return
        x, y, th = pose
        if self.last_pose is not None:
            lx, ly, lth = self.last_pose
            if (math.hypot(x - lx, y - ly) > 0.03
                    or abs(wrap_angle(th - lth)) > 0.05):
                self.last_pose_change_ts = now
        self.last_pose = pose
        self._maybe_reset_replans(x, y)
        if now - self.last_pose_change_ts > 10.0 and now >= self.cmd_until:
            self.stop("Robot is not moving (stalled) - stopped for safety.", "danger")
            return

        lidar_d, lidar_t = self.get_lidar()
        if self.lidar_enabled:
            fresh = lidar_d is not None and (now - lidar_t) <= 2.0
            if not fresh:
                self.send_stop()
                if self.lidar_stale_since == 0.0:
                    self.lidar_stale_since = now
                self._status("Waiting for fresh lidar data - holding stop...", "warn")
                if now - self.lidar_stale_since > 3.0:
                    self.stop("Lidar data stale - stopped for safety.", "danger")
                return
            self.lidar_stale_since = 0.0

        if self.mode == "nav":
            self._step_nav(now, pose, lidar_d)
        elif self.mode == "explore":
            self._step_explore(now, pose, lidar_d)
        else:
            self.stop("Unknown task mode - stopped.", "danger")

    # ---- planning helpers ---- #
    def _obstacle_radius(self) -> float:
        """Clearance radius (metres) used for detected/live obstacle discs.

        Includes the robot radius so a planned path around the disc keeps the
        body clear, and leaves enough room for the LiDAR detour.
        """
        return max(0.30, float(self.robot_radius) + 0.20)

    def _live_scan_points(self, map_, pose=None,
                          max_range: float = 3.5) -> list[tuple[float, float]]:
        if self.get_scan is None:
            return []
        try:
            scan = self.get_scan()
        except Exception:
            return []
        if scan is None:
            return []
        if isinstance(scan, tuple) and len(scan) == 2:
            pts, ts = scan
        else:
            pts, ts = scan, time.time()
        if pts is None or len(pts) == 0:
            return []
        try:
            if ts is not None and (time.time() - float(ts)) > 3.0:
                return []
            near = (pose[0], pose[1]) if pose is not None else None
            return map_.unmapped_scan_points(pts, near_xy=near,
                                             max_range=max_range)
        except Exception:
            return []

    def _extra_mask(self, map_, pose=None, radius=None, *,
                    include_live: bool = True,
                    include_temp: bool = True) -> Optional[np.ndarray]:
        pts: list[tuple[float, float]] = []
        if include_temp and self.temp_obs:
            pts.extend(self.temp_obs)
        if include_live:
            pts.extend(self._live_scan_points(map_, pose))
        if not pts:
            return None
        r = self._obstacle_radius() if radius is None else max(0.05, float(radius))
        try:
            return map_.extra_obstacle_mask(pts, r)
        except Exception:
            return None

    def _plan_with_obstacles(self, map_, start_xy, goal_xy, pose=None
                             ) -> Optional[list[tuple[float, float]]]:
        """A* plan that includes temporary and freshly scanned obstacles.

        Tries the full clearance first, then smaller obstacle-disc radii and
        (if live scan noise is over-blocking) a temp-only plan. Known temporary
        obstacles detected by the front LiDAR are never ignored completely.
        """
        live_pts = self._live_scan_points(map_, pose)
        has_temp = bool(self.temp_obs)
        has_live = bool(live_pts)
        if not has_temp and not has_live:
            return map_.plan(start_xy, goal_xy, self.robot_radius)
        r_full = self._obstacle_radius()
        r_small = max(float(self.robot_radius) + 0.06,
                      min(0.18, r_full * 0.6))
        radii = [r_full]
        if r_small < r_full - 1e-6:
            radii.append(r_small)
        attempts: list[tuple[float, bool, bool]] = []
        if has_temp and has_live:
            for r in radii:
                attempts.append((r, True, True))
                attempts.append((r, False, True))
            for r in radii:
                attempts.append((r, True, False))
        elif has_temp:
            for r in radii:
                attempts.append((r, False, True))
        else:  # has_live only
            for r in radii:
                attempts.append((r, True, False))
        for r, inc_live, inc_temp in attempts:
            mask = self._extra_mask(
                map_, pose, radius=r,
                include_live=inc_live, include_temp=inc_temp,
            )
            path = map_.plan(start_xy, goal_xy, self.robot_radius, mask)
            if path is not None:
                return path
        if not has_temp:
            # Only live scan points were present (e.g. preview planning):
            # fall back to the static map if the scan cloud is too dense.
            return map_.plan(start_xy, goal_xy, self.robot_radius)
        return None

    def _plan_leg(self, pose) -> Optional[list[tuple[float, float]]]:
        map_ = self.get_map()
        if (map_ is None or not getattr(map_, "calibrated", False)
                or self.goal_idx >= len(self.nodes)):
            return None
        return self._plan_with_obstacles(
            map_, (pose[0], pose[1]), self.nodes[self.goal_idx], pose
        )

    def _ray_blocked(self, blocked, map_, x: float, y: float, th: float,
                     distance: float) -> bool:
        res = float(map_.resolution or 0.05)
        step = max(0.02, res * 0.5)
        n = max(1, int(math.ceil(distance / step)))
        ct, st = math.cos(th), math.sin(th)
        for i in range(1, n + 1):
            d = distance * i / n
            try:
                px, py = map_.world_to_pixel(x + ct * d, y + st * d)
            except Exception:
                return True
            c, r = int(round(px)), int(round(py))
            if c < 0 or c >= map_.w or r < 0 or r >= map_.h:
                return True
            if blocked[r, c]:
                return True
        return False

    def _forward_clear(self, map_, pose, target_dist: float) -> bool:
        """Check that driving straight ahead for the next step is clear.

        Mapped walls are checked for a short lookahead (prevents corner
        cutting). Temporary / live obstacle discs are checked out to the
        LiDAR stop distance so that, after an obstacle replan, the follower
        turns onto the detour instead of driving straight back into the same
        obstacle and replanning forever.
        """
        x, y, th = pose
        try:
            blocked_map = map_.inflate(float(self.robot_radius))
        except Exception:
            blocked_map = None
        if blocked_map is not None:
            d_map = max(0.10, min(0.25, float(target_dist)))
            if self._ray_blocked(blocked_map, map_, x, y, th, d_map):
                return False
        try:
            mask = self._extra_mask(map_, pose)
        except Exception:
            mask = None
        if mask is not None:
            d_extra = max(0.45, float(self.obstacle_distance) + 0.05)
            if self._ray_blocked(mask, map_, x, y, th, d_extra):
                return False
        return True

    def _hard_forward_clear(self, map_, pose, distance: float = 0.20) -> bool:
        """Check the next small step against physical robot-size obstacle discs."""
        try:
            blocked_map = map_.inflate(float(self.robot_radius))
            if self._ray_blocked(
                blocked_map, map_, pose[0], pose[1], pose[2], distance
            ):
                return False
            r_hard = max(float(self.robot_radius) + 0.10, 0.15)
            mask = self._extra_mask(map_, pose, radius=r_hard)
            if mask is not None and self._ray_blocked(
                mask, map_, pose[0], pose[1], pose[2], distance
            ):
                return False
        except Exception:
            return False
        return True

    def _turn_cmd_deg(self, err_deg: float, force_turn: bool) -> int:
        deg = clamp(err_deg, -12.0, 12.0)
        min_step = 1.0 if force_turn else 4.0
        if abs(deg) < min_step:
            deg = math.copysign(min_step, deg if deg != 0.0 else 1.0)
        cmd = -round(deg) if self.invert_turn else round(deg)
        if cmd == 0:
            cmd = 1 if deg > 0 else -1
        return cmd

    def _maybe_reset_replans(self, x: float, y: float) -> None:
        if self._avoid_start_pose is not None:
            ax, ay = self._avoid_start_pose
            if math.hypot(x - ax, y - ay) > 0.20:
                self._avoid_start_pose = None
        if self._replan_origin is not None:
            ox, oy = self._replan_origin
            if math.hypot(x - ox, y - oy) > 0.6:
                self.replans = 0
                self._replan_origin = None

    # ---- waypoint follower ---- #
    def _step_nav(self, now: float, pose, lidar_d) -> None:
        x, y, th = pose
        map_ = self.get_map()
        nodes = self.nodes
        if self.goal_idx >= len(nodes):
            self._finish("Arrived. Navigation complete.", "ok")
            return
        node = nodes[self.goal_idx]
        dist_node = math.hypot(node[0] - x, node[1] - y)
        if dist_node <= 0.15:
            self.send_stop()
            self.goal_idx += 1
            self.replans = 0
            self._replan_origin = None
            self.cmd_until = 0.0
            self.wait_until = 0.0
            if self.goal_idx >= len(nodes):
                self._finish(
                    f"Arrived at final waypoint {len(nodes)}. Navigation complete.",
                    "ok",
                )
                return
            self.temp_obs = []
            leg = self._plan_leg(pose)
            if leg is None:
                self.stop(
                    f"No A* path from here to waypoint {self.goal_idx + 1} - stopped.",
                    "danger",
                )
                return
            self.path = leg
            self.set_path(leg)
            self.wait_until = now + 0.25
            self._status(
                f"Reached waypoint {self.goal_idx}/{len(nodes)}. "
                f"Next: waypoint {self.goal_idx + 1} "
                f"({path_length(leg):.2f} m leg)...",
                "info",
            )
            return

        if now < self.wait_until:
            return
        if now < self.cmd_until:
            if not (self.move_done_ts > self.cmd_sent
                    and now - self.cmd_sent > 0.08):
                return
        if self._pending_replan:
            self._pending_replan = False
            self.path = []
            self.set_path([])
        if not self.path:
            leg = self._plan_leg(pose)
            if leg is None:
                self.stop(
                    f"No A* path to waypoint {self.goal_idx + 1} - stopped.",
                    "danger",
                )
                return
            self.path = leg
            self.set_path(leg)

        target = pick_lookahead(self.path, (x, y), self.lookahead)
        heading_err = wrap_angle(
            math.atan2(target[1] - y, target[0] - x) - th
        )
        err_deg = math.degrees(heading_err)
        target_dist = math.hypot(target[0] - x, target[1] - y)
        force_turn = False
        if abs(err_deg) <= self.heading_tolerance_deg and abs(err_deg) > 1.0:
            if map_ is not None:
                force_turn = not self._forward_clear(map_, pose, target_dist)
        if abs(err_deg) > self.heading_tolerance_deg or force_turn:
            cmd_ang = self._turn_cmd_deg(err_deg, force_turn)
            self.send_move(f"move[0,{cmd_ang}]")
            self.cmd_sent = now
            self.cmd_until = now + abs(cmd_ang) / 40.0 + 0.20
            self._status(
                f"Waypoint {self.goal_idx + 1}/{len(nodes)}  turning "
                f"{'left' if cmd_ang > 0 else 'right'} {abs(cmd_ang)} deg  "
                f"(heading err {err_deg:+.0f} deg, dist {dist_node:.2f} m)",
                "info",
            )
            return

        if self.lidar_enabled and lidar_d is not None and lidar_d < self.obstacle_distance:
            suppress = False
            if self._avoid_start_pose is not None and map_ is not None:
                ax, ay = self._avoid_start_pose
                if (math.hypot(x - ax, y - ay) < 0.20
                        and self._hard_forward_clear(map_, pose, 0.20)):
                    # Just replanned around this obstacle: let the detour
                    # turn/step get moving even if the front sensor still sees
                    # the same obstacle while we are pointing away from it.
                    suppress = True
            if not suppress:
                self._handle_obstacle(now, pose, node, lidar_d, "nav")
                return

        target_dist = math.hypot(target[0] - x, target[1] - y)
        step_mm = int(max(40, min(120, round(target_dist * 1000 / 20.0) * 20)))
        self.send_move(f"move[{step_mm},0]")
        self.cmd_sent = now
        self.cmd_until = now + (step_mm / 1000.0) / 0.3 + 0.20
        self._status(
            f"Waypoint {self.goal_idx + 1}/{len(nodes)}  forward {step_mm} mm  "
            f"(heading err {err_deg:+.0f} deg, dist {dist_node:.2f} m)",
            "info",
        )

    # ---- frontier exploration ---- #
    def _step_explore(self, now: float, pose, lidar_d) -> None:
        map_ = self.get_map()
        x, y, th = pose
        if now >= self.explore_deadline:
            cov = map_.coverage()
            self._finish(
                f"Exploration time limit reached ({self.explore_minutes:.1f} min): "
                f"{self.explore_goal_count} goals visited, map free "
                f"{cov['free_pct']:.1f}% / unknown {cov['unknown_pct']:.1f}%. "
                f"Click SAVE MAP to store the new map.",
                "warn",
            )
            return
        if self.explore_max_goals and self.explore_goal_count >= self.explore_max_goals:
            self._finish(
                f"Exploration goal limit reached ({self.explore_goal_count}).", "ok"
            )
            return
        if self.goal is None:
            self._explore_pick_goal(pose, now)
            return

        gx, gy = self.goal
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal <= 0.15:
            self.send_stop()
            self.explore_tried.append((gx, gy))
            self.explore_goal_count += 1
            self.explore_fail = 0
            self.goal = None
            self.path = []
            self.set_path([])
            self.cmd_until = 0.0
            self.wait_until = now + 0.15
            self.replans = 0
            self._replan_origin = None
            self.temp_obs = []
            self._pending_replan = False
            cov = map_.coverage()
            self._status(
                f"Reached frontier goal {self.explore_goal_count} at "
                f"({gx:.2f}, {gy:.2f}). Looking for the next frontier... "
                f"(free {cov['free_pct']:.1f}% / unknown {cov['unknown_pct']:.1f}%)",
                "ok",
            )
            return

        if now < self.wait_until:
            return
        if now < self.cmd_until:
            if not (self.move_done_ts > self.cmd_sent
                    and now - self.cmd_sent > 0.08):
                return
        if self._pending_replan:
            self._pending_replan = False
            self.path = []
            self.set_path([])
        if not self.path:
            leg = self._plan_with_obstacles(
                map_, (x, y), self.goal, pose
            )
            if leg is None:
                self.explore_tried.append(self.goal)
                self.goal = None
                self.explore_fail += 1
                self._status(
                    "Frontier goal unreachable - skipping it "
                    f"(attempt {self.explore_fail}).",
                    "warn",
                )
                if self.explore_fail >= 6:
                    self._finish(
                        "Too many unreachable frontier goals - exploration stopped.",
                        "warn",
                    )
                return
            self.path = leg
            self.set_path(leg)

        target = pick_lookahead(self.path, (x, y), self.lookahead)
        heading_err = wrap_angle(
            math.atan2(target[1] - y, target[0] - x) - th
        )
        err_deg = math.degrees(heading_err)
        target_dist = math.hypot(target[0] - x, target[1] - y)
        force_turn = False
        if abs(err_deg) <= self.heading_tolerance_deg and abs(err_deg) > 1.0:
            force_turn = not self._forward_clear(map_, pose, target_dist)
        if abs(err_deg) > self.heading_tolerance_deg or force_turn:
            cmd_ang = self._turn_cmd_deg(err_deg, force_turn)
            self.send_move(f"move[0,{cmd_ang}]")
            self.cmd_sent = now
            self.cmd_until = now + abs(cmd_ang) / 40.0 + 0.20
            self._status(
                f"Exploring -> frontier goal {self.explore_goal_count + 1}  "
                f"turning {'left' if cmd_ang > 0 else 'right'} {abs(cmd_ang)} deg  "
                f"(dist {dist_goal:.2f} m, goal at {gx:.2f}, {gy:.2f})",
                "info",
            )
            return

        if self.lidar_enabled and lidar_d is not None and lidar_d < self.obstacle_distance:
            suppress = False
            if self._avoid_start_pose is not None:
                ax, ay = self._avoid_start_pose
                if (math.hypot(x - ax, y - ay) < 0.20
                        and self._hard_forward_clear(map_, pose, 0.20)):
                    suppress = True
            if not suppress:
                self._handle_obstacle(now, pose, self.goal, lidar_d, "explore")
                return

        target_dist = math.hypot(target[0] - x, target[1] - y)
        step_mm = int(max(40, min(120, round(target_dist * 1000 / 20.0) * 20)))
        self.send_move(f"move[{step_mm},0]")
        self.cmd_sent = now
        self.cmd_until = now + (step_mm / 1000.0) / 0.3 + 0.20
        self._status(
            f"Exploring -> frontier goal {self.explore_goal_count + 1}  "
            f"forward {step_mm} mm  (dist {dist_goal:.2f} m, "
            f"goal at {gx:.2f}, {gy:.2f})",
            "info",
        )

    def _explore_pick_goal(self, pose, now: float) -> bool:
        map_ = self.get_map()
        if map_ is None or not getattr(map_, "calibrated", False):
            self._status("Waiting for a calibrated map...", "warn")
            return False
        cov = map_.coverage()
        try:
            g = map_.frontier_goal(
                (pose[0], pose[1]),
                radius_m=self.robot_radius,
                min_cells=self.explore_min_cells,
                max_clusters=80,
                avoid=list(self.explore_tried),
                avoid_dist=0.45,
            )
        except Exception as exc:
            self._finish(
                f"Frontier search error: {type(exc).__name__}: {exc}", "danger"
            )
            return False
        if g is None:
            self._finish(
                f"Exploration complete: {self.explore_goal_count} frontier goals "
                f"visited, no reachable frontiers left. Map free "
                f"{cov['free_pct']:.1f}% / unknown {cov['unknown_pct']:.1f}%. "
                f"Click SAVE MAP to store the new map.",
                "ok",
            )
            return False
        self.goal = (float(g["wx"]), float(g["wy"]))
        self.path = list(g.get("path") or [])
        self.set_path(self.path)
        self.wait_until = now + 0.25
        self.cmd_until = 0.0
        self.replans = 0
        self._replan_origin = None
        self.temp_obs = []
        self._pending_replan = False
        self._status(
            f"Exploration goal {self.explore_goal_count + 1}: frontier at "
            f"({g['wx']:.2f}, {g['wy']:.2f}) [{g['size']} cells, "
            f"{path_length(self.path):.2f} m] ...",
            "info",
        )
        return True

    # ---- obstacle handling ---- #
    def _handle_obstacle(self, now: float, pose, goal_world,
                         d: float, mode: str) -> None:
        self.send_stop()
        x, y, th = pose
        dd = clamp(float(d), 0.15, 2.0)
        ox = x + math.cos(th) * dd
        oy = y + math.sin(th) * dd
        if not any(math.hypot(ox - px, oy - py) < 0.15
                   for px, py in self.temp_obs):
            self.temp_obs.append((ox, oy))
        if self._replan_origin is None:
            self._replan_origin = (x, y)
        self.replans += 1

        def skip_or_stop(reason: str) -> None:
            if mode != "explore":
                self.stop(reason, "danger")
                return
            self.explore_tried.append(tuple(goal_world))
            self.goal = None
            self.path = []
            self.set_path([])
            self.replans = 0
            self._replan_origin = None
            self.temp_obs = []
            self.explore_fail += 1
            self._status(reason, "warn")
            if self.explore_fail >= 6:
                self._finish(
                    "Too many blocked frontier goals - exploration stopped.", "warn"
                )

        if self.replans > 8:
            skip_or_stop(
                f"Obstacle ahead at {dd:.2f} m - too many replans, "
                f"{'skipping frontier goal' if mode == 'explore' else 'stopped'}."
            )
            return
        map_ = self.get_map()
        path = None
        if map_ is not None and getattr(map_, "calibrated", False):
            path = self._plan_with_obstacles(
                map_, (x, y), goal_world, pose
            )
        if path is None:
            skip_or_stop(
                f"Obstacle ahead at {dd:.2f} m - no alternate path, "
                f"{'skipping frontier goal' if mode == 'explore' else 'stopped'}."
            )
            return
        self.path = path
        self.set_path(path)
        self.cmd_until = 0.0
        self.wait_until = now + 0.35
        self._avoid_start_pose = (x, y)
        self.last_pose_change_ts = now
        self._status(
            f"OBSTACLE AHEAD at {dd:.2f} m - stopped and replanned A* around it "
            f"(attempt {self.replans}, {path_length(path):.2f} m leg).",
            "warn",
        )


# --------------------------------------------------------------------------- #
# Main window
# --------------------------------------------------------------------------- #
class SlamStudioWindow(QtWidgets.QMainWindow):
    def __init__(self, host: str = DEFAULT_HOST, port: Optional[str] = None,
                 speed: int = DEFAULT_SPEED,
                 obstacle_distance: float = DEFAULT_OBSTACLE_DISTANCE,
                 robot_radius: float = DEFAULT_ROBOT_RADIUS,
                 no_lidar: bool = False,
                 auto_connect: bool = True,
                 auto_serial: bool = True,
                 dry_run: bool = False):
        super().__init__()
        self.setWindowTitle("REEMAN SLAM Studio")
        self.resize(1480, 940)

        # ---- state ---- #
        self.host = normalize_host(host)
        self.dry_run = bool(dry_run)
        self.auto_serial = bool(auto_serial)
        self.serial = SerialLink()
        self.map_store = MapStore(MAP_DIR)
        self.events: "queue.Queue[tuple]" = queue.Queue()

        # HTTP state
        self._http_stop: Optional[threading.Event] = None
        self._http_active = False
        self._http_last_success = 0.0
        self._http_last_error = ""
        self._http_pose = None      # (x, y, theta, ts)
        self._http_laser = None     # (np.ndarray Nx2, ts)
        self._http_battery = None   # (dict, ts)
        self._http_speed = None     # (dict, ts)
        self._current_map_info = ("", "", 0.0)

        # serial telemetry
        self.serial_pose = None     # (x, y, theta)
        self.serial_pose_time = 0.0
        self.robot_mode: Optional[int] = None
        self.lidar_distance: Optional[float] = None
        self.lidar_last_time = 0.0
        self.lidar_stale_s = 3.0
        self.lidar_enabled = not no_lidar
        self.obstacle_distance = max(0.05, float(obstacle_distance))
        self._last_heartbeat = 0.0

        # teleop state
        self.speed = int(clamp(speed, 1, 100))
        self.robot_radius = float(robot_radius)
        self.invert_turn = False
        self.pressed: set[str] = set()
        self._last_move_cmd = "move[0,0]"
        self._last_motion_send = 0.0
        self._move_done_ts = 0.0
        self._obstacle_blocked = False
        self._last_nav_tick = 0.0

        # mapping state
        self._mapping_pending = False
        self._saving_map = False
        self._mapping_save_started = 0.0

        # map / calibration state
        self.map = None
        self.map_path: Optional[Path] = None
        self._map_rev = 0
        self._map_fetch_busy = False
        self._map_refresh_next = 0.0
        self._auto_calib_busy = False
        self._auto_calib_tried: set[str] = set()
        self._robot_maps: list[dict] = []

        # waypoints / routes / trajectory
        self.waypoints: list[dict] = []
        self.routes: dict[str, list[dict]] = {}
        self.preview_path: list[tuple[float, float]] = []
        self.trajectory: list[tuple[float, float]] = []
        self._last_traj_pose = None
        self._last_jump_pose = None
        self._jump_times: list[float] = []

        # view state
        self._view_world = True
        self._add_waypoint_mode = False
        self._pick_reloc_mode = False
        self._frontier_show = True
        self._frontier_cache: list[tuple[float, float]] = []
        self._frontier_rev = -1
        self._frontier_min_cells_used = -1
        self._wp_label_items: list = []
        self._dirty = True
        self._health_sig = None

        # task state
        self._active = False
        self._task_mode: Optional[str] = None
        self._status_text = ""
        self._status_level = "muted"
        self._closed = False

        self.nav = Navigator(
            send_move=self._robot_move,
            send_stop=self._robot_stop,
            get_pose=self._get_pose,
            get_lidar=self._get_lidar_state,
            get_map=lambda: self.map,
            set_status=self._set_task_status,
            set_path=self._on_nav_path,
            on_state_change=self._on_task_state_change,
            get_scan=self._get_scan_state,
        )
        self.nav.robot_radius = self.robot_radius
        self.nav.obstacle_distance = self.obstacle_distance
        self.nav.lidar_enabled = self.lidar_enabled

        # ---- build UI ---- #
        pg.setConfigOptions(antialias=True, background=BG_DEEP, foreground=TEXT)
        self._build_ui()
        self._apply_style()
        self._refresh_local_map_combo()
        self._update_connection_labels()
        self._update_map_labels()
        self._update_calib_ui_from_map()
        self._update_calib_status("No local map loaded.", "muted")
        self._update_task_buttons()
        self._update_health()
        self._refresh_ports()
        if port:
            self.port_combo.setCurrentText(str(port))

        # Application-level key filter: arrow keys must work no matter which
        # Drive / Map control (slider, spin box, scroll area, button) has focus.
        self._app = QtWidgets.QApplication.instance()
        if self._app is not None:
            self._app.installEventFilter(self)

        # ---- timers ---- #
        self._events_timer = QtCore.QTimer(self)
        self._events_timer.timeout.connect(self._drain_events)
        self._events_timer.start(40)

        self._control_timer = QtCore.QTimer(self)
        self._control_timer.timeout.connect(self._control_tick)
        self._control_timer.start(50)

        self._ui_timer = QtCore.QTimer(self)
        self._ui_timer.timeout.connect(self._ui_tick)
        self._ui_timer.start(400)

        if auto_connect:
            QtCore.QTimer.singleShot(120, self._startup_connect)

    # ------------------------------------------------------------------ #
    # UI construction
    # ------------------------------------------------------------------ #
    def _set_status(self, text: str, level: str = "muted") -> None:
        self._status_text = text
        self._status_level = level
        if hasattr(self, "lbl_status"):
            color = LEVEL_COLORS.get(level, MUTED)
            self.lbl_status.setText(text)
            self.lbl_status.setStyleSheet(
                f"color:{color}; padding:3px 6px; background:#111c33; "
                f"border:1px solid #334155; border-radius:4px;"
            )

    def _set_task_status(self, text: str, level: str = "info") -> None:
        self._set_status(text, level)
        if hasattr(self, "lbl_nav_status"):
            color = LEVEL_COLORS.get(level, MUTED)
            for lbl in (self.lbl_nav_status, self.lbl_explore_status):
                lbl.setText(text)
                lbl.setStyleSheet(f"color:{color};")
        if level == "danger":
            self._log(f"TASK: {text}")

    def _log(self, msg: str) -> None:
        if not hasattr(self, "log_view"):
            return
        stamp = time.strftime("%H:%M:%S")
        try:
            self.log_view.appendPlainText(f"[{stamp}] {msg}")
        except Exception:
            pass

    def _make_button(self, text: str, slot=None, *, color: Optional[str] = None,
                     height: int = 28, tooltip: str = "") -> QtWidgets.QPushButton:
        b = QtWidgets.QPushButton(text)
        if slot is not None:
            b.clicked.connect(slot)
        if color:
            b.setStyleSheet(
                f"QPushButton {{ background:{color}; color:white; font-weight:bold; "
                f"border:1px solid {color}; border-radius:5px; padding:5px 8px; }}"
                f"QPushButton:hover {{ background:{color}; }}"
            )
        b.setMinimumHeight(height)
        if tooltip:
            b.setToolTip(tooltip)
        return b

    def _make_label(self, text: str = "", *, color: str = TEXT,
                    wrap: bool = True, bold: bool = False) -> QtWidgets.QLabel:
        lbl = QtWidgets.QLabel(text)
        lbl.setWordWrap(wrap)
        weight = "bold" if bold else "normal"
        lbl.setStyleSheet(f"color:{color}; font-weight:{weight}; background:transparent;")
        return lbl

    def _form_row(self, form: QtWidgets.QFormLayout, label: str,
                  widget, wrap: bool = False) -> None:
        lbl = QtWidgets.QLabel(label)
        lbl.setStyleSheet(f"color:{MUTED}; background:transparent;")
        if wrap:
            lbl.setWordWrap(True)
        form.addRow(lbl, widget)

    def _group(self, title: str) -> tuple[QtWidgets.QGroupBox, QtWidgets.QVBoxLayout]:
        gb = QtWidgets.QGroupBox(title)
        lay = QtWidgets.QVBoxLayout(gb)
        lay.setContentsMargins(10, 16, 10, 10)
        lay.setSpacing(6)
        return gb, lay

    def _scroll_page(self) -> tuple[QtWidgets.QScrollArea, QtWidgets.QVBoxLayout]:
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(
            QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff
        )
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)
        lay.setAlignment(QtCore.Qt.AlignmentFlag.AlignTop)
        scroll.setWidget(page)
        return scroll, lay

    def _build_ui(self) -> None:
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # ---- top bar ---- #
        top = QtWidgets.QHBoxLayout()
        top.setSpacing(10)
        title = QtWidgets.QLabel("REEMAN SLAM Studio")
        title.setStyleSheet(
            f"color:{INFO}; font-size:15pt; font-weight:bold; background:transparent;"
        )
        top.addWidget(title)
        sub = QtWidgets.QLabel("onboard SLAM · map · localization · exploration · waypoints")
        sub.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        top.addWidget(sub)
        top.addStretch(1)
        self.lbl_conn_top = self._make_label("HTTP: offline", wrap=False)
        self.lbl_serial_top = self._make_label("Serial: disconnected", wrap=False)
        self.lbl_mode_top = self._make_label("Mode: --", wrap=False)
        self.lbl_batt_top = self._make_label("Battery: --", wrap=False)
        self.lbl_health_top = QtWidgets.QLabel("LOCALIZATION: --")
        self.lbl_health_top.setStyleSheet(
            f"color:{TEXT}; background:{PANEL}; border-radius:10px; "
            f"padding:4px 10px; font-weight:bold;"
        )
        for lbl in (self.lbl_conn_top, self.lbl_serial_top,
                    self.lbl_mode_top, self.lbl_batt_top):
            top.addWidget(lbl)
        top.addWidget(self.lbl_health_top)
        self.stop_btn = QtWidgets.QPushButton("■  STOP")
        self.stop_btn.setStyleSheet(
            f"QPushButton {{ background:{DANGER}; color:white; font-weight:bold; "
            f"font-size:11pt; border-radius:6px; padding:6px 14px; }}"
            f"QPushButton:hover {{ background:#dc2626; }}"
        )
        self.stop_btn.setMinimumSize(130, 40)
        self.stop_btn.setToolTip("Emergency stop: cancel task and send move[0,0] (Space)")
        self.stop_btn.clicked.connect(self.emergency_stop)
        top.addWidget(self.stop_btn)
        root.addLayout(top)

        # ---- splitter: left tabs + right plot ---- #
        splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.setMinimumWidth(430)
        self.tabs.setMaximumWidth(600)

        self._robot_tab_index = self.tabs.addTab(self._tab_robot(), "Robot")
        self._maps_tab_index = self.tabs.addTab(self._tab_maps(), "Maps")
        self._drive_tab_index = self.tabs.addTab(self._tab_drive(), "Drive / Map")
        self._nav_tab_index = self.tabs.addTab(self._tab_navigate(), "Navigate")
        self._explore_tab_index = self.tabs.addTab(self._tab_explore(), "Explore")
        self._reloc_tab_index = self.tabs.addTab(self._tab_relocalize(), "Relocalize")
        self.tabs.currentChanged.connect(self._on_tab_changed)

        right = QtWidgets.QWidget()
        rl = QtWidgets.QVBoxLayout(right)
        rl.setContentsMargins(0, 0, 0, 0)
        rl.setSpacing(4)

        bar = QtWidgets.QHBoxLayout()
        bar.setSpacing(6)
        self.btn_fit = self._make_button("Fit map", self._fit_view)
        self.btn_center = self._make_button("Center on robot", self._center_on_robot)
        self.chk_follow = QtWidgets.QCheckBox("Follow robot")
        self.chk_follow.setStyleSheet(f"color:{TEXT};")
        self.chk_frontiers = QtWidgets.QCheckBox("Show frontiers")
        self.chk_frontiers.setChecked(True)
        self.chk_frontiers.setStyleSheet(f"color:{TEXT};")
        self.chk_frontiers.toggled.connect(self._on_frontier_toggle)
        self.btn_export_view = self._make_button("Export view PNG", self.export_view_png)
        bar.addWidget(self.btn_fit)
        bar.addWidget(self.btn_center)
        bar.addWidget(self.chk_follow)
        bar.addWidget(self.chk_frontiers)
        bar.addWidget(self.btn_export_view)
        bar.addStretch(1)
        self.lbl_cursor = self._make_label("cursor: --", color=MUTED, wrap=False)
        bar.addWidget(self.lbl_cursor)
        rl.addLayout(bar)

        pg.setConfigOptions(antialias=True, background=BG_DEEP, foreground=TEXT)
        self.plot = pg.PlotWidget(background=BG_DEEP)
        self.plot.setAspectLocked(True)
        self.plot.showGrid(x=True, y=True, alpha=0.12)
        self.plot.setLabel("bottom", "x (m)")
        self.plot.setLabel("left", "y (m)")
        self.plot.setMenuEnabled(False)
        rl.addWidget(self.plot, 1)

        legend = self._make_label(
            "white = free · teal = unknown · dark = wall · cyan = live lidar · "
            "green = robot + trajectory · magenta = A* path · yellow = waypoints · "
            "orange = frontiers · red square = current goal",
            color=MUTED, wrap=False,
        )
        legend.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        rl.addWidget(legend)

        self._build_plot_items()
        self._wire_plot()

        splitter.addWidget(self.tabs)
        splitter.addWidget(right)
        splitter.setStretchFactor(1, 1)
        splitter.setSizes([470, 1010])
        root.addWidget(splitter, 1)

        # ---- event log + status line ---- #
        self.log_view = QtWidgets.QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumHeight(86)
        self.log_view.setMaximumBlockCount(300)
        self.log_view.setStyleSheet(
            f"background:{BG_DEEP}; color:{MUTED}; border:1px solid {TILE}; "
            f"font-family:Consolas; font-size:8pt;"
        )
        root.addWidget(self.log_view)

        self.lbl_status = QtWidgets.QLabel("Ready.")
        self.lbl_status.setStyleSheet(
            f"color:{MUTED}; padding:3px 6px; background:#111c33; "
            f"border:1px solid {TILE}; border-radius:4px;"
        )
        root.addWidget(self.lbl_status)

    def _tab_robot(self):
        scroll, lay = self._scroll_page()

        gb, gl = self._group("Web API (HTTP)")
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
        self.host_edit = QtWidgets.QLineEdit(self.host)
        self.host_edit.setPlaceholderText(DEFAULT_HOST)
        form.addRow("Robot host", self.host_edit)
        gl.addLayout(form)
        row = QtWidgets.QHBoxLayout()
        self.btn_http_connect = self._make_button("Connect HTTP", self.connect_http, color="#0284c7")
        self.btn_http_disconnect = self._make_button("Disconnect", self.disconnect_http)
        row.addWidget(self.btn_http_connect)
        row.addWidget(self.btn_http_disconnect)
        gl.addLayout(row)
        self.lbl_http_detail = self._make_label("HTTP: offline", color=MUTED)
        self.lbl_pose_detail = self._make_label("Pose: --", color=TEXT)
        self.lbl_laser_detail = self._make_label("Laser: --", color=TEXT)
        self.lbl_speed_detail = self._make_label("Speed: --", color=TEXT)
        self.lbl_battery_detail = self._make_label("Battery: --", color=TEXT)
        self.lbl_current_map_detail = self._make_label("Current map: --", color=TEXT)
        for w in (self.lbl_http_detail, self.lbl_pose_detail, self.lbl_laser_detail,
                  self.lbl_speed_detail, self.lbl_battery_detail,
                  self.lbl_current_map_detail):
            gl.addWidget(w)
        lay.addWidget(gb)

        gb, gl = self._group("Serial link (motion + telemetry)")
        row = QtWidgets.QHBoxLayout()
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setEditable(True)
        row.addWidget(self.port_combo, 1)
        row.addWidget(self._make_button("Refresh", self._refresh_ports))
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        self.btn_serial_connect = self._make_button("Connect serial", lambda: self.connect_serial(), color="#16a34a")
        self.btn_serial_disconnect = self._make_button("Disconnect", self.disconnect_serial)
        row.addWidget(self.btn_serial_connect)
        row.addWidget(self.btn_serial_disconnect)
        gl.addLayout(row)
        self.lbl_serial_detail = self._make_label("Serial: disconnected", color=MUTED)
        self.lbl_robot_mode = self._make_label("Robot mode: --", color=TEXT)
        self.lbl_lidar_front = self._make_label("Front lidar: --", color=TEXT)
        for w in (self.lbl_serial_detail, self.lbl_robot_mode, self.lbl_lidar_front):
            gl.addWidget(w)
        note = self._make_label(
            "Only one program may hold the serial port. Close reeman_remote.py "
            "before connecting here. Arrow keys drive only while the Drive / Map "
            "tab is selected; Space is always emergency stop.",
            color=MUTED, wrap=True,
        )
        note.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        gl.addWidget(note)
        lay.addWidget(gb)

        gb, gl = self._group("Localization health")
        self.health_rows: dict[str, QtWidgets.QLabel] = {}
        self.health_titles: dict[str, QtWidgets.QLabel] = {}
        grid = QtWidgets.QGridLayout()
        grid.setColumnStretch(1, 1)
        keys = [
            "HTTP link", "Serial link", "Robot pose", "Laser scan",
            "Map match", "Pose in map", "Scan alignment", "Pose stability",
            "E-stop switch", "Battery", "Front lidar (serial)",
        ]
        for r, key in enumerate(keys):
            t = QtWidgets.QLabel(key)
            t.setStyleSheet(f"color:{MUTED}; background:transparent; font-weight:bold;")
            v = self._make_label("--", color=MUTED, wrap=True)
            self.health_titles[key] = t
            self.health_rows[key] = v
            grid.addWidget(t, r, 0, QtCore.Qt.AlignmentFlag.AlignTop)
            grid.addWidget(v, r, 1)
        gl.addLayout(grid)
        lay.addWidget(gb)
        lay.addStretch(1)
        return scroll

    def _tab_maps(self):
        scroll, lay = self._scroll_page()

        gb, gl = self._group("Robot maps")
        self.lbl_robot_current = self._make_label("Robot current map: --", color=TEXT)
        gl.addWidget(self.lbl_robot_current)
        self.robot_map_list = QtWidgets.QListWidget()
        self.robot_map_list.setMinimumHeight(130)
        self.robot_map_list.setSelectionMode(
            QtWidgets.QAbstractItemView.SelectionMode.SingleSelection
        )
        gl.addWidget(self.robot_map_list)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("Refresh", lambda: self._refresh_robot_map_list_async(quiet=False)))
        row.addWidget(self._make_button("Download current", self._download_current_map_clicked))
        row.addWidget(self._make_button("Download selected", self._download_selected_map))
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("Apply to robot", self._apply_selected_map))
        row.addWidget(self._make_button("Rename alias", self._rename_selected_map))
        row.addWidget(self._make_button("Move to trash", self._trash_selected_map))
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("Import local PNG to robot", self._import_map_to_robot))
        gl.addLayout(row)
        self.lbl_map_op = self._make_label("", color=MUTED)
        gl.addWidget(self.lbl_map_op)
        lay.addWidget(gb)

        gb, gl = self._group("Local maps (maps/)")
        row = QtWidgets.QHBoxLayout()
        self.local_map_combo = QtWidgets.QComboBox()
        self.local_map_combo.activated.connect(self._local_map_combo_activated)
        row.addWidget(self.local_map_combo, 1)
        row.addWidget(self._make_button("Refresh", lambda: self._refresh_local_map_combo(keep_stem=self._current_stem())))
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("Load selected", self._load_selected_local_map, color="#0284c7"))
        row.addWidget(self._make_button("Reload from disk", self._reload_current_map))
        gl.addLayout(row)
        self.lbl_local_map_info = self._make_label("No map loaded.", color=MUTED)
        gl.addWidget(self.lbl_local_map_info)
        lay.addWidget(gb)

        gb, gl = self._group("Calibration (world metres ↔ map pixels)")
        note = self._make_label(
            "px = (world_x - origin_x) / resolution\n"
            "py = (origin_y - world_y) / resolution\n"
            "origin_y is the world y at image row 0 (top). Auto-calibrate fits "
            "the robot's live pose + laser scan to the current map's walls.",
            color=MUTED, wrap=True,
        )
        note.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        gl.addWidget(note)
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
        self.spin_res = QtWidgets.QDoubleSpinBox()
        self.spin_res.setDecimals(5)
        self.spin_res.setRange(0.0001, 10.0)
        self.spin_res.setSingleStep(0.001)
        self.spin_res.setValue(0.15)
        self.spin_ox = QtWidgets.QDoubleSpinBox()
        self.spin_ox.setDecimals(3)
        self.spin_ox.setRange(-100000.0, 100000.0)
        self.spin_ox.setSingleStep(0.1)
        self.spin_oy = QtWidgets.QDoubleSpinBox()
        self.spin_oy.setDecimals(3)
        self.spin_oy.setRange(-100000.0, 100000.0)
        self.spin_oy.setSingleStep(0.1)
        self._form_row(form, "resolution (m/px)", self.spin_res)
        self._form_row(form, "origin_x (m)", self.spin_ox)
        self._form_row(form, "origin_y top (m)", self.spin_oy)
        gl.addLayout(form)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("Apply calibration", self.apply_manual_calibration))
        row.addWidget(self._make_button("Auto-calibrate (live)", self.auto_calibrate_now, color="#7c3aed"))
        gl.addLayout(row)
        self.lbl_calib_status = self._make_label("No local map loaded.", color=MUTED)
        gl.addWidget(self.lbl_calib_status)
        self.lbl_coverage = self._make_label("Coverage: --", color=TEXT)
        gl.addWidget(self.lbl_coverage)
        lay.addWidget(gb)
        lay.addStretch(1)
        return scroll

    def _tab_drive(self):
        scroll, lay = self._scroll_page()

        gb, gl = self._group("Onboard SLAM mapping mode")
        row = QtWidgets.QHBoxLayout()
        self.btn_start_mapping = self._make_button(
            "START MAPPING", self.start_mapping, color="#2563eb", height=36,
            tooltip="Serial model:mapping - enter mapping mode (robot stops first)",
        )
        self.btn_save_map = self._make_button(
            "SAVE MAP", self.save_map, color="#16a34a", height=36,
            tooltip="Stop robot and save the mapped map (serial save_map, returns to navigation)",
        )
        row.addWidget(self.btn_start_mapping)
        row.addWidget(self.btn_save_map)
        gl.addLayout(row)
        self.lbl_mapping_status = self._make_label(
            "Mapping mode: --", color=MUTED
        )
        gl.addWidget(self.lbl_mapping_status)
        note = self._make_label(
            "Manual mapping: START MAPPING → drive with arrow keys or buttons → "
            "SAVE MAP. Autonomous exploration: START MAPPING → Explore tab.",
            color=MUTED, wrap=True,
        )
        note.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        gl.addWidget(note)
        lay.addWidget(gb)

        gb, gl = self._group("Teleoperation (serial only, single-axis)")
        self.banner = QtWidgets.QLabel(
            "OBSTACLE PREVENTION ON - waiting for lidar front distance..."
        )
        self.banner.setWordWrap(True)
        self.banner.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        gl.addWidget(self.banner)

        speed_row = QtWidgets.QHBoxLayout()
        speed_row.addWidget(QtWidgets.QLabel("Speed"))
        self.speed_slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        self.speed_slider.setRange(1, 100)
        self.speed_slider.setValue(self.speed)
        self.speed_slider.valueChanged.connect(self._on_speed_changed)
        speed_row.addWidget(self.speed_slider, 1)
        self.lbl_speed_value = self._make_label(f"{self.speed}%", color=TEXT, wrap=False)
        self.lbl_speed_value.setMinimumWidth(42)
        speed_row.addWidget(self.lbl_speed_value)
        gl.addLayout(speed_row)

        grid = QtWidgets.QGridLayout()
        grid.setSpacing(6)
        self.tele_buttons: dict[str, QtWidgets.QPushButton] = {}
        for key, text, row_, col_ in (
            ("Up", "▲ Forward", 0, 1),
            ("Left", "◀ Turn L", 1, 0),
            ("Stop", "■ STOP", 1, 1),
            ("Right", "Turn R ▶", 1, 2),
            ("Down", "▼ Backward", 2, 1),
        ):
            b = QtWidgets.QPushButton(text)
            b.setMinimumHeight(40)
            if key == "Stop":
                b.setStyleSheet(
                    f"QPushButton {{ background:{DANGER}; color:white; font-weight:bold; "
                    f"border-radius:5px; }}"
                )
                b.clicked.connect(self.emergency_stop)
            else:
                b.pressed.connect(lambda k=key: self._tele_button_press(k))
                b.released.connect(lambda k=key: self._tele_button_release(k))
            self.tele_buttons[key] = b
            grid.addWidget(b, row_, col_)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 1)
        gl.addLayout(grid)

        row = QtWidgets.QHBoxLayout()
        self.chk_lidar = QtWidgets.QCheckBox("LiDAR obstacle stopping")
        self.chk_lidar.setChecked(self.lidar_enabled)
        self.chk_lidar.toggled.connect(self._on_lidar_toggle)
        row.addWidget(self.chk_lidar)
        self.chk_invert_turn = QtWidgets.QCheckBox("Invert turn (T)")
        self.chk_invert_turn.toggled.connect(self._on_invert_toggle)
        row.addWidget(self.chk_invert_turn)
        gl.addLayout(row)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("Obstacle stop distance (m)"))
        self.spin_obstacle = QtWidgets.QDoubleSpinBox()
        self.spin_obstacle.setDecimals(2)
        self.spin_obstacle.setRange(0.15, 2.0)
        self.spin_obstacle.setSingleStep(0.05)
        self.spin_obstacle.setValue(self.obstacle_distance)
        self.spin_obstacle.valueChanged.connect(self._on_obstacle_distance_changed)
        row.addWidget(self.spin_obstacle)
        row.addStretch(1)
        gl.addLayout(row)

        self.lbl_cmd = self._make_label("last serial command: move[0,0]", color=MUTED)
        gl.addWidget(self.lbl_cmd)
        lay.addWidget(gb)

        gb, gl = self._group("Controls")
        txt = self._make_label(
            "Arrow keys: forward/back/left/right (only when this tab is selected).\n"
            "Space: emergency STOP.  T: invert turn direction.\n"
            "No diagonal driving: forward/back takes priority over turn keys, and "
            "every command is either move[distance,0] or move[0,angle].",
            color=MUTED, wrap=True,
        )
        txt.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        gl.addWidget(txt)
        lay.addWidget(gb)
        lay.addStretch(1)
        return scroll

    def _tab_navigate(self):
        scroll, lay = self._scroll_page()

        gb, gl = self._group("Waypoints")
        self.wp_list = QtWidgets.QListWidget()
        self.wp_list.setMinimumHeight(130)
        self.wp_list.setSelectionMode(
            QtWidgets.QAbstractItemView.SelectionMode.SingleSelection
        )
        self.wp_list.itemDoubleClicked.connect(self._rename_waypoint_dialog)
        gl.addWidget(self.wp_list)
        row = QtWidgets.QHBoxLayout()
        self.btn_add_wp = QtWidgets.QPushButton("Add at map click")
        self.btn_add_wp.setCheckable(True)
        self.btn_add_wp.toggled.connect(self._on_add_wp_toggled)
        row.addWidget(self.btn_add_wp)
        row.addWidget(self._make_button("Undo last", self._undo_waypoint))
        row.addWidget(self._make_button("Remove selected", self._remove_selected_waypoint))
        row.addWidget(self._make_button("Clear all", self._clear_waypoints))
        gl.addLayout(row)
        hint = self._make_label(
            "Enable 'Add at map click', then left-click the calibrated map to add "
            "world-coordinate waypoints. Double-click a list item to rename it.",
            color=MUTED, wrap=True,
        )
        hint.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        gl.addWidget(hint)
        lay.addWidget(gb)

        gb, gl = self._group("Persistent routes")
        row = QtWidgets.QHBoxLayout()
        self.route_combo = QtWidgets.QComboBox()
        self.route_combo.setEditable(True)
        self.route_combo.setMinimumWidth(150)
        row.addWidget(self.route_combo, 1)
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("Save route", self._save_route))
        row.addWidget(self._make_button("Load route", self._load_route))
        row.addWidget(self._make_button("Delete route", self._delete_route))
        gl.addLayout(row)
        self.lbl_route_info = self._make_label("", color=MUTED)
        gl.addWidget(self.lbl_route_info)
        lay.addWidget(gb)

        gb, gl = self._group("A* navigation")
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
        self.spin_radius = QtWidgets.QDoubleSpinBox()
        self.spin_radius.setDecimals(2)
        self.spin_radius.setRange(0.05, 1.0)
        self.spin_radius.setSingleStep(0.05)
        self.spin_radius.setValue(DEFAULT_ROBOT_RADIUS)
        self.spin_lookahead = QtWidgets.QDoubleSpinBox()
        self.spin_lookahead.setDecimals(2)
        self.spin_lookahead.setRange(0.15, 1.0)
        self.spin_lookahead.setSingleStep(0.05)
        self.spin_lookahead.setValue(DEFAULT_LOOKAHEAD)
        self.spin_heading_tol = QtWidgets.QDoubleSpinBox()
        self.spin_heading_tol.setDecimals(0)
        self.spin_heading_tol.setRange(5.0, 60.0)
        self.spin_heading_tol.setSingleStep(5.0)
        self.spin_heading_tol.setValue(DEFAULT_HEADING_TOLERANCE_DEG)
        self.spin_heading_tol.setToolTip(
            "How far off the path heading may be before the robot turns. "
            "The robot cannot drive diagonally, so a larger value means fewer "
            "stop-and-turn corrections."
        )
        self._form_row(form, "Robot radius (m)", self.spin_radius)
        self._form_row(form, "Lookahead (m)", self.spin_lookahead)
        self._form_row(form, "Heading tol (°)", self.spin_heading_tol)
        gl.addLayout(form)
        row = QtWidgets.QHBoxLayout()
        self.btn_plan_route = self._make_button("Plan preview", self.plan_route_preview)
        self.btn_start_nav = self._make_button(
            "Start navigation", self.start_navigation, color="#16a34a"
        )
        self.btn_stop_nav = self._make_button(
            "Stop task", lambda: self.nav.stop("Stopped by operator.", "warn"),
            color="#b45309",
        )
        row.addWidget(self.btn_plan_route)
        row.addWidget(self.btn_start_nav)
        row.addWidget(self.btn_stop_nav)
        gl.addLayout(row)
        self.lbl_nav_status = self._make_label("", color=MUTED)
        gl.addWidget(self.lbl_nav_status)
        note = self._make_label(
            "The robot's onboard SLAM must be in navigation mode and the loaded map "
            "must be the robot's current map. Motion is serial-only with LiDAR "
            "stopping, A* replanning, lidar-stale hold/stop and stall detection.",
            color=MUTED, wrap=True,
        )
        note.setStyleSheet(f"color:{MUTED}; font-size:8pt; background:transparent;")
        gl.addWidget(note)
        lay.addWidget(gb)
        lay.addStretch(1)
        return scroll

    def _tab_explore(self):
        scroll, lay = self._scroll_page()

        gb, gl = self._group("Autonomous frontier exploration")
        intro = self._make_label(
            "Explores unknown space on the robot's onboard SLAM map. The robot must "
            "be in MAPPING mode (Drive / Map tab → START MAPPING). While exploring, "
            "this app periodically downloads the live exported map, finds free/unknown "
            "frontiers, plans A* paths and drives over serial with LiDAR obstacle "
            "stopping and stall detection. When no reachable frontiers remain (or "
            "the time limit is reached), stop and SAVE MAP to keep the new map.",
            color=MUTED, wrap=True,
        )
        intro.setStyleSheet(f"color:{TEXT}; font-size:8pt; background:transparent;")
        gl.addWidget(intro)
        lay.addWidget(gb)

        gb, gl = self._group("Parameters")
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
        self.spin_min_cells = QtWidgets.QSpinBox()
        self.spin_min_cells.setRange(2, 100)
        self.spin_min_cells.setValue(DEFAULT_MIN_FRONTIER_CELLS)
        self.spin_map_refresh = QtWidgets.QDoubleSpinBox()
        self.spin_map_refresh.setRange(1.0, 15.0)
        self.spin_map_refresh.setDecimals(1)
        self.spin_map_refresh.setSingleStep(0.5)
        self.spin_map_refresh.setValue(DEFAULT_MAP_REFRESH_S)
        self.spin_explore_minutes = QtWidgets.QDoubleSpinBox()
        self.spin_explore_minutes.setRange(0.5, 60.0)
        self.spin_explore_minutes.setDecimals(1)
        self.spin_explore_minutes.setSingleStep(0.5)
        self.spin_explore_minutes.setValue(DEFAULT_EXPLORE_MINUTES)
        self.spin_max_goals = QtWidgets.QSpinBox()
        self.spin_max_goals.setRange(0, 500)
        self.spin_max_goals.setValue(0)
        self.spin_max_goals.setSpecialValueText("unlimited")
        self._form_row(form, "Min frontier cells", self.spin_min_cells)
        self._form_row(form, "Live map refresh (s)", self.spin_map_refresh)
        self._form_row(form, "Time limit (min)", self.spin_explore_minutes)
        self._form_row(form, "Max goals (0 = unlimited)", self.spin_max_goals)
        gl.addLayout(form)
        self.chk_auto_save = QtWidgets.QCheckBox(
            "Auto SAVE MAP when exploration finishes"
        )
        self.chk_auto_save.setStyleSheet(f"color:{TEXT};")
        gl.addWidget(self.chk_auto_save)
        lay.addWidget(gb)

        gb, gl = self._group("Exploration control")
        row = QtWidgets.QHBoxLayout()
        self.btn_start_explore = self._make_button(
            "Start exploration", self.start_exploration, color="#16a34a"
        )
        self.btn_stop_explore = self._make_button(
            "Stop exploration",
            lambda: self.nav.stop("Exploration stopped by operator.", "warn"),
            color="#b45309",
        )
        self.btn_stop_save_explore = self._make_button(
            "Stop & Save Map", self.save_map, color="#2563eb"
        )
        row.addWidget(self.btn_start_explore)
        row.addWidget(self.btn_stop_explore)
        row.addWidget(self.btn_stop_save_explore)
        gl.addLayout(row)
        self.lbl_explore_status = self._make_label("", color=MUTED)
        gl.addWidget(self.lbl_explore_status)
        self.lbl_explore_stats = self._make_label("Coverage: --", color=TEXT)
        gl.addWidget(self.lbl_explore_stats)
        lay.addWidget(gb)
        lay.addStretch(1)
        return scroll

    def _tab_relocalize(self):
        scroll, lay = self._scroll_page()

        gb, gl = self._group("Relocalization (HTTP)")
        note = self._make_label(
            "Use only when the robot's localization/pose is wrong. Keep the robot "
            "stationary. 'Reloc absolute' forces the given pose; 'Reloc pose' resets "
            "localization to the given pose. Applying a map on the robot relocates "
            "it to the charging pile by default.",
            color=MUTED, wrap=True,
        )
        note.setStyleSheet(f"color:{TEXT}; font-size:8pt; background:transparent;")
        gl.addWidget(note)
        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
        self.spin_rx = QtWidgets.QDoubleSpinBox()
        self.spin_rx.setDecimals(3)
        self.spin_rx.setRange(-1000.0, 1000.0)
        self.spin_rx.setSingleStep(0.05)
        self.spin_ry = QtWidgets.QDoubleSpinBox()
        self.spin_ry.setDecimals(3)
        self.spin_ry.setRange(-1000.0, 1000.0)
        self.spin_ry.setSingleStep(0.05)
        self.spin_rtheta = QtWidgets.QDoubleSpinBox()
        self.spin_rtheta.setDecimals(1)
        self.spin_rtheta.setRange(-180.0, 180.0)
        self.spin_rtheta.setSingleStep(5.0)
        self.spin_rtheta.setSuffix(" deg")
        self._form_row(form, "x (m)", self.spin_rx)
        self._form_row(form, "y (m)", self.spin_ry)
        self._form_row(form, "heading", self.spin_rtheta)
        gl.addLayout(form)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button("From current pose", self._reloc_from_pose))
        self.btn_pick_reloc = QtWidgets.QPushButton("Pick on map")
        self.btn_pick_reloc.setCheckable(True)
        self.btn_pick_reloc.toggled.connect(self._on_pick_reloc_toggled)
        row.addWidget(self.btn_pick_reloc)
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button(
            "Relocalize absolute (/cmd/reloc_absolute)",
            self.relocalize_absolute, color="#b91c1c",
        ))
        gl.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self._make_button(
            "Relocalize pose (/cmd/reloc_pose)",
            self.relocalize_pose, color="#7c3aed",
        ))
        gl.addLayout(row)
        self.lbl_reloc_status = self._make_label("", color=MUTED)
        gl.addWidget(self.lbl_reloc_status)
        lay.addWidget(gb)

        gb, gl = self._group("Current robot pose")
        self.lbl_reloc_pose = self._make_label("Pose: --", color=TEXT)
        gl.addWidget(self.lbl_reloc_pose)
        lay.addWidget(gb)
        lay.addStretch(1)
        return scroll

    def _build_plot_items(self) -> None:
        self.map_img = pg.ImageItem(axisOrder="row-major")
        self.plot.addItem(self.map_img)

        self.laser_item = pg.ScatterPlotItem(
            size=3, pen=None, brush=pg.mkBrush(56, 189, 248, 210)
        )
        self.plot.addItem(self.laser_item)

        self.traj_item = pg.PlotDataItem(pen=pg.mkPen("#22c55e", width=1.5))
        self.plot.addItem(self.traj_item)

        self.path_item = pg.PlotDataItem(pen=pg.mkPen("#f472b6", width=2.5))
        self.plot.addItem(self.path_item)

        self.frontier_item = pg.ScatterPlotItem(
            size=9, symbol="o",
            pen=pg.mkPen("#f59e0b", width=1.5),
            brush=pg.mkBrush(0, 0, 0, 0),
        )
        self.plot.addItem(self.frontier_item)

        self.waypoint_item = pg.ScatterPlotItem(
            size=11, symbol="o",
            pen=pg.mkPen("#fde047", width=2.0),
            brush=pg.mkBrush(0, 0, 0, 0),
        )
        self.plot.addItem(self.waypoint_item)

        self.goal_item = pg.ScatterPlotItem(
            size=14, symbol="s",
            pen=pg.mkPen("#f43f5e", width=2.0),
            brush=pg.mkBrush(0, 0, 0, 0),
        )
        self.plot.addItem(self.goal_item)

        self.robot_item = pg.ScatterPlotItem(
            size=12, symbol="o",
            pen=pg.mkPen("#052e16", width=1.0),
            brush=pg.mkBrush("#22c55e"),
        )
        self.plot.addItem(self.robot_item)

        self.heading_item = pg.PlotDataItem(pen=pg.mkPen("#22c55e", width=3.0))
        self.plot.addItem(self.heading_item)

        self.uncal_text = pg.TextItem(
            "Map is not calibrated\nMaps tab → Auto-calibrate or enter calibration",
            color=WARN, anchor=(0.5, 0.5),
        )
        self.uncal_text.setVisible(False)
        self.plot.addItem(self.uncal_text)

    def _wire_plot(self) -> None:
        scene = self.plot.scene()
        scene.sigMouseClicked.connect(self._on_plot_clicked)
        scene.sigMouseMoved.connect(self._on_mouse_moved)

    def _apply_style(self) -> None:
        self.setStyleSheet(f"""
            QMainWindow, QWidget {{
                background: {BG}; color: {TEXT};
                font-family: "Segoe UI"; font-size: 9pt;
            }}
            QLabel {{ background: transparent; }}
            QGroupBox {{
                border: 1px solid {TILE}; border-radius: 6px;
                margin-top: 12px; padding-top: 6px;
                font-weight: bold; color: #cbd5e1;
            }}
            QGroupBox::title {{
                subcontrol-origin: margin; left: 10px; padding: 0 4px;
            }}
            QPushButton {{
                background: {TILE}; color: {TEXT};
                border: 1px solid #475569; border-radius: 5px;
                padding: 5px 8px;
            }}
            QPushButton:hover {{ background: #475569; }}
            QPushButton:disabled {{ color: #64748b; background: {PANEL}; border-color: {TILE}; }}
            QPushButton:checked {{ background: #0369a1; border-color: {INFO}; }}
            QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QPlainTextEdit, QListWidget {{
                background: {BG_DEEP}; color: {TEXT};
                border: 1px solid {TILE}; border-radius: 4px; padding: 3px;
            }}
            QComboBox QAbstractItemView {{
                background: {BG_DEEP}; color: {TEXT};
                selection-background-color: {TILE};
            }}
            QTabWidget::pane {{ border: 1px solid {TILE}; }}
            QTabBar::tab {{
                background: {PANEL}; color: #cbd5e1;
                padding: 6px 9px; border: 1px solid {TILE}; border-bottom: none;
            }}
            QTabBar::tab:selected {{ background: {TILE}; color: white; }}
            QScrollArea {{ border: none; background: {BG}; }}
            QScrollArea > QWidget > QWidget {{ background: {BG}; }}
            QCheckBox {{ color: #e2e8f0; spacing: 5px; }}
            QSlider::groove:horizontal {{ height: 4px; background: {TILE}; }}
            QSlider::handle:horizontal {{
                background: {INFO}; width: 14px; margin: -5px 0; border-radius: 7px;
            }}
            QSplitter::handle {{ background: {PANEL}; }}
        """)

    # ------------------------------------------------------------------ #
    # Connections / background polling
    # ------------------------------------------------------------------ #
    def _startup_connect(self) -> None:
        if self._closed:
            return
        self.connect_http()
        if self.auto_serial:
            self.connect_serial()

    def _refresh_ports(self, *_args) -> None:
        ports: list[str] = []
        if list_ports is not None:
            try:
                ports = [p.device for p in list_ports.comports()]
            except Exception:
                ports = []
        current = self.port_combo.currentText().strip() if hasattr(self, "port_combo") else ""
        self.port_combo.blockSignals(True)
        self.port_combo.clear()
        self.port_combo.addItem("auto")
        for p in sorted(set(ports)):
            self.port_combo.addItem(p)
        if current and (current == "auto" or current in ports):
            self.port_combo.setCurrentText(current)
        else:
            # Prefer COM16 (known robot port) if present, else auto.
            self.port_combo.setCurrentText("COM16" if "COM16" in ports else "auto")
        self.port_combo.blockSignals(False)

    @staticmethod
    def _http_worker(host: str, stop: threading.Event,
                     events: "queue.Queue[tuple]") -> None:
        cli = RobotClient(host)
        i = 0
        try:
            while not stop.is_set():
                t0 = time.time()
                ev: dict = {"host": host, "ts": time.time()}
                try:
                    ev["pose"] = cli.get_pose()
                except Exception as exc:
                    ev["pose_err"] = f"{type(exc).__name__}: {exc}"
                try:
                    ev["speed"] = cli.get_speed()
                except Exception as exc:
                    ev["speed_err"] = str(exc)
                if i % 2 == 0:
                    try:
                        ev["laser"] = cli.get_laser()
                    except Exception as exc:
                        ev["laser_err"] = str(exc)
                if i % 4 == 0:
                    try:
                        ev["battery"] = cli.get_battery()
                    except Exception as exc:
                        ev["battery_err"] = str(exc)
                    try:
                        ev["current_map"] = cli.get_current_map()
                    except Exception as exc:
                        ev["current_map_err"] = str(exc)
                if stop.is_set():
                    break
                events.put(("http", ev))
                i += 1
                stop.wait(max(0.05, 0.25 - (time.time() - t0)))
        finally:
            cli.close()

    def connect_http(self, *_args) -> None:
        host = normalize_host(self.host_edit.text() if hasattr(self, "host_edit") else self.host)
        self.host = host
        if hasattr(self, "host_edit"):
            self.host_edit.setText(host)
        if self._http_stop is not None:
            self._http_stop.set()
        self._http_stop = threading.Event()
        self._http_active = True
        self._http_last_success = 0.0
        self._http_last_error = ""
        stop = self._http_stop
        threading.Thread(
            target=self._http_worker, args=(host, stop, self.events), daemon=True
        ).start()
        self._set_status(f"Connecting to robot web API at {host} ...", "info")
        self._log(f"HTTP poller started for {host}")
        self._refresh_robot_map_list_async(quiet=True)
        self._update_connection_labels()

    def disconnect_http(self, *_args) -> None:
        if self._http_stop is not None:
            self._http_stop.set()
        self._http_stop = None
        self._http_active = False
        self._http_pose = None
        self._http_laser = None
        self._http_battery = None
        self._http_speed = None
        self._http_last_success = 0.0
        self._set_status("HTTP disconnected.", "muted")
        self._log("HTTP poller stopped")
        self._update_connection_labels()
        self._update_health()
        self._dirty = True

    def _http_connected(self) -> bool:
        return (
            self._http_last_success > 0.0
            and time.time() - self._http_last_success < 3.0
        )

    def _on_http(self, ev: dict) -> None:
        if not self._http_active or ev.get("host") != self.host:
            return
        ts = float(ev.get("ts", time.time()))
        got = False
        if "pose" in ev:
            x, y, th = ev["pose"]
            self._http_pose = (x, y, th, ts)
            got = True
            self._track_pose(x, y, th, ts)
        if "laser" in ev:
            self._http_laser = (ev["laser"], ts)
            got = True
        if "speed" in ev:
            self._http_speed = (ev["speed"], ts)
            got = True
        if "battery" in ev:
            self._http_battery = (ev["battery"], ts)
            got = True
        if "current_map" in ev:
            cm = ev["current_map"]
            if isinstance(cm, dict):
                name = str(cm.get("name") or "")
                alias = str(cm.get("alias") or "")
                old_name, old_alias = self._current_map_info[0], self._current_map_info[1]
                self._current_map_info = (name, alias, ts)
                if (name, alias) != (old_name, old_alias):
                    self._on_current_map_changed()
            got = True
        if got:
            self._http_last_success = ts
        errs = [f"{k}: {v}" for k, v in ev.items() if k.endswith("_err")]
        self._http_last_error = "; ".join(errs)[:240] if errs else ""
        self._dirty = True

    def connect_serial(self, port: Optional[str] = None, quiet: bool = False) -> bool:
        if self.serial.connected:
            return True
        if port is None:
            choice = self.port_combo.currentText().strip() if hasattr(self, "port_combo") else "auto"
            port = None if (not choice or choice.lower() == "auto") else choice
        try:
            actual = self.serial.connect(port)
        except Exception as exc:
            msg = f"Serial connect failed: {type(exc).__name__}: {exc}"
            self._set_status(msg, "danger")
            self._log(msg)
            self._update_connection_labels()
            return False
        self._log(f"Serial connected on {actual}")
        # Read-only / pose-stream startup handshake (same as reeman_remote.py)
        self.serial.send("nav:get_pose[on]")
        if self.lidar_enabled:
            self.serial.send("switch_lidar[on]")
        self.serial.send("keep_connect")
        self.serial.send("hostname:get")
        self.serial.send("model:request")
        self.serial.send("ip:request")
        self._last_heartbeat = time.time()
        if not quiet:
            self._set_status(f"Serial connected on {actual}. Ready.", "ok")
        self._update_connection_labels()
        self._update_task_buttons()
        return True

    def disconnect_serial(self, *_args) -> None:
        if self.nav.active:
            self.nav.stop("Serial disconnected - task stopped.", "warn")
        self.pressed.clear()
        try:
            self._robot_stop()
        except Exception:
            pass
        if self.serial.connected:
            try:
                if self.lidar_enabled:
                    self.serial.send("switch_lidar[off]")
                self.serial.send("nav:get_pose[off]")
            except Exception:
                pass
        port = self.serial.port
        self.serial.close()
        self.serial_pose = None
        self.serial_pose_time = 0.0
        self.robot_mode = None
        self.lidar_distance = None
        self.lidar_last_time = 0.0
        self._set_status(f"Serial disconnected ({port or '--'}).", "muted")
        self._log(f"Serial disconnected from {port or '--'}")
        self._update_connection_labels()
        self._update_task_buttons()
        self._dirty = True

    # ------------------------------------------------------------------ #
    # Serial frame handling
    # ------------------------------------------------------------------ #
    def _handle_serial_frame(self, text: str) -> None:
        m = _POSE_RE.match(text)
        if m:
            try:
                x, y, th = float(m.group(1)), float(m.group(2)), float(m.group(3))
            except ValueError:
                return
            self.serial_pose = (x, y, th)
            self.serial_pose_time = time.time()
            self._dirty = True
            return
        m = _MODEL_RE.match(text)
        if m:
            try:
                mode = int(m.group(1))
            except ValueError:
                return
            self._handle_model_frame(mode)
            return
        m = _LASER_RE.match(text)
        if m:
            try:
                d = float(m.group(1))
            except ValueError:
                return
            self.lidar_distance = d
            self.lidar_last_time = time.time()
            if (self.pressed and "Up" in self.pressed
                    and not self._active and self._obstacle_in_front()):
                self._obstacle_blocked = True
                self._manual_apply()
            return
        if text.startswith("move:done"):
            self._move_done_ts = time.time()
            if self.nav.active:
                self.nav.note_move_done(self._move_done_ts)
            return
        if text.startswith("save_map"):
            self._log(f"robot reply: {text[:100]}")
            return

    def _handle_model_frame(self, mode: int) -> None:
        prev = self.robot_mode
        self.robot_mode = mode
        name = MODES.get(mode, f"unknown({mode})")
        if mode != prev:
            self._log(f"Robot mode: {name}")
        if mode == 2 and self._mapping_pending:
            self._mapping_pending = False
            self._saving_map = False
            self._set_mapping_status(
                "Mapping mode active. Drive teleop or use Explore tab, then SAVE MAP.",
                "ok",
            )
        elif mode == 1:
            was_saving = self._saving_map
            self._mapping_pending = False
            if was_saving:
                self._saving_map = False
                self._set_mapping_status(
                    "Map saved - robot returned to navigation mode. Refreshing maps...",
                    "ok",
                )
                self._log("save_map confirmed (robot mode: navigation); refreshing map list")
                self._set_status("Map saved. Downloading current map...", "ok")
                self._refresh_robot_map_list_async(quiet=True)
                self._refresh_current_map_async(select_after=True, quiet=False)
            elif prev == 2:
                self._set_mapping_status(
                    "Robot is in navigation mode.", "muted"
                )
        elif mode == 3:
            self._set_mapping_status("Incremental mapping mode active.", "ok")
        self._update_connection_labels()

    def _set_mapping_status(self, text: str, level: str = "muted") -> None:
        if hasattr(self, "lbl_mapping_status"):
            color = LEVEL_COLORS.get(level, MUTED)
            self.lbl_mapping_status.setText(text)
            self.lbl_mapping_status.setStyleSheet(f"color:{color};")

    # ------------------------------------------------------------------ #
    # Pose / lidar accessors
    # ------------------------------------------------------------------ #
    def _get_pose(self) -> Optional[tuple[float, float, float]]:
        now = time.time()
        if self.serial_pose is not None and now - self.serial_pose_time <= 1.0:
            return self.serial_pose
        if self._http_pose is not None and now - self._http_pose[3] <= 2.5:
            return self._http_pose[:3]
        return None

    def _get_lidar_state(self) -> tuple[Optional[float], float]:
        return self.lidar_distance, self.lidar_last_time

    def _get_scan_state(self) -> tuple[Optional[np.ndarray], float]:
        if self._http_laser is None:
            return None, 0.0
        return self._http_laser

    def _track_pose(self, x: float, y: float, th: float, ts: float) -> None:
        if self._last_jump_pose is not None:
            px, py, pth, pts = self._last_jump_pose
            dt = ts - pts
            if 0.0 < dt <= 2.0 and (
                math.hypot(x - px, y - py) > 0.45
                or abs(wrap_angle(th - pth)) > math.radians(50.0)
            ):
                self._jump_times.append(ts)
        self._last_jump_pose = (x, y, th, ts)
        self._jump_times = [t for t in self._jump_times if ts - t <= 15.0]
        if self.map is not None and getattr(self.map, "calibrated", False):
            last = self._last_traj_pose
            if (last is None
                    or math.hypot(x - last[0], y - last[1]) > 0.03
                    or abs(wrap_angle(th - last[2])) > math.radians(5.0)):
                self.trajectory.append((x, y))
                self._last_traj_pose = (x, y, th)
                if len(self.trajectory) > 6000:
                    del self.trajectory[:1000]

    def _on_current_map_changed(self) -> None:
        name, alias, _ = self._current_map_info
        self._log(
            "Robot current map: "
            + ((f"{alias} [{name}]" if alias else name) or "(none)")
        )
        self._update_map_labels()
        self._update_robot_map_list_selection()
        self._maybe_auto_calibrate()

    # ------------------------------------------------------------------ #
    # Event loop drain
    # ------------------------------------------------------------------ #
    def _drain_events(self) -> None:
        # HTTP events / callbacks
        for _ in range(200):
            try:
                item = self.events.get_nowait()
            except queue.Empty:
                break
            try:
                kind = item[0]
                if kind == "http":
                    self._on_http(item[1])
                elif kind == "callback":
                    item[1]()
                elif kind == "map_fetch_done":
                    self._on_map_fetch_done(item[1], item[2])
                elif kind == "calib_done":
                    self._on_calib_done(item[1], item[2])
            except Exception as exc:
                self._log(f"Event error: {type(exc).__name__}: {exc}")
        # Serial frames
        for _ in range(300):
            try:
                item = self.serial.queue.get_nowait()
            except queue.Empty:
                break
            try:
                if item[0] == "frame":
                    self._handle_serial_frame(item[1])
                elif item[0] == "error":
                    self._log(f"Serial error: {item[1]}")
                    self._set_status(f"Serial error: {item[1]}", "danger")
            except Exception as exc:
                self._log(f"Serial frame error: {type(exc).__name__}: {exc}")
        if self._dirty:
            self._dirty = False
            self._redraw_overlays()

    # ------------------------------------------------------------------ #
    # Connection / health display
    # ------------------------------------------------------------------ #
    def _update_connection_labels(self) -> None:
        if not hasattr(self, "lbl_conn_top"):
            return
        http_ok = self._http_connected()
        self.lbl_conn_top.setText(f"HTTP: {'online' if http_ok else 'offline'}")
        self.lbl_conn_top.setStyleSheet(
            f"color:{ACCENT if http_ok else MUTED}; background:transparent;"
        )
        serial_ok = self.serial.connected
        port = f" {self.serial.port}" if serial_ok and self.serial.port else ""
        self.lbl_serial_top.setText(
            f"Serial:{' connected' + port if serial_ok else ' disconnected'}"
        )
        self.lbl_serial_top.setStyleSheet(
            f"color:{ACCENT if serial_ok else MUTED}; background:transparent;"
        )
        mode = MODES.get(self.robot_mode, "--") if self.robot_mode is not None else "--"
        self.lbl_mode_top.setText(f"Mode: {mode}")
        self.lbl_mode_top.setStyleSheet(
            f"color:{WARN if self.robot_mode == 2 else TEXT}; background:transparent;"
        )
        bat = "--"
        bcol = MUTED
        if self._http_battery is not None:
            b = self._http_battery[0]
            try:
                val = int(b.get("battery"))
                bat = f"{val}%"
                bcol = ACCENT if val > 30 else (WARN if val > 15 else DANGER)
            except (TypeError, ValueError):
                bat = "--"
        self.lbl_batt_top.setText(f"Battery: {bat}")
        self.lbl_batt_top.setStyleSheet(f"color:{bcol}; background:transparent;")
        # Robot tab details
        if hasattr(self, "lbl_http_detail"):
            self.lbl_http_detail.setText(
                f"HTTP: {'ONLINE' if http_ok else 'OFFLINE'}  ({self.host})"
                + (f"  last error: {self._http_last_error}" if self._http_last_error else "")
            )
            self.lbl_http_detail.setStyleSheet(
                f"color:{ACCENT if http_ok else DANGER};"
            )
            self.lbl_serial_detail.setText(
                f"Serial: {'connected on ' + str(self.serial.port) if serial_ok else 'disconnected'}"
                + (f"  ·  {len(self.serial.sent)} cmds sent" if serial_ok else "")
            )
            self.lbl_serial_detail.setStyleSheet(
                f"color:{ACCENT if serial_ok else MUTED};"
            )
            self.lbl_robot_mode.setText(
                f"Robot mode: {mode}" + ("  (mapping)" if self.robot_mode == 2 else "")
            )
            self.lbl_robot_mode.setStyleSheet(
                f"color:{WARN if self.robot_mode == 2 else TEXT};"
            )

    def _update_health(self) -> None:
        if not hasattr(self, "health_rows"):
            return
        now = time.time()
        http_ok = self._http_connected()
        pose = self._get_pose()
        pose_source = "none"
        pose_age = None
        if pose is not None:
            if self.serial_pose is not None and now - self.serial_pose_time <= 1.0:
                pose_source = "serial"
                pose_age = now - self.serial_pose_time
            elif self._http_pose is not None:
                pose_source = "http"
                pose_age = now - self._http_pose[3]

        laser_age = (now - self._http_laser[1]) if self._http_laser else None
        laser_pts = self._http_laser[0] if self._http_laser else None
        laser_n = int(len(laser_pts)) if laser_pts is not None else 0

        items: list[tuple[str, str, str]] = []
        items.append(("HTTP link", "ONLINE" if http_ok else "OFFLINE",
                       "ok" if http_ok else "danger"))
        serial_ok = self.serial.connected
        items.append(("Serial link",
                       f"connected on {self.serial.port}" if serial_ok
                       else "disconnected - motion disabled",
                       "ok" if serial_ok else "warn"))
        if pose is None:
            items.append(("Robot pose", "LOST - no fresh pose available", "danger"))
        else:
            lvl = "ok" if (pose_age is not None and pose_age < 2.0) else "warn"
            items.append(("Robot pose",
                           f"OK ({pose_source}, age {pose_age:.1f} s)", lvl))
        if laser_age is None:
            items.append(("Laser scan", "NO DATA", "warn"))
        elif laser_age > 3.0:
            items.append(("Laser scan", f"STALE (age {laser_age:.1f} s)", "warn"))
        else:
            items.append(("Laser scan",
                           f"OK ({laser_n} points, age {laser_age:.1f} s)", "ok"))

        name, alias, _ = self._current_map_info
        map_match_level = "muted"
        if self.map is None:
            items.append(("Map match", "No local map loaded", "warn"))
            map_match_level = "warn"
        elif not getattr(self.map, "calibrated", False):
            items.append(("Map match", "Loaded map is NOT calibrated", "danger"))
            map_match_level = "danger"
        elif not name and not alias:
            items.append(("Map match", "Robot current map unknown (HTTP offline?)", "warn"))
            map_match_level = "warn"
        elif self.map_path is not None and self.map_store.match_current(
                self.map_path.stem, name, alias):
            items.append(("Map match", "Loaded map matches the robot's current map", "ok"))
            map_match_level = "ok"
        else:
            items.append(("Map match", "Loaded map is NOT the robot's current map", "danger"))
            map_match_level = "danger"

        align_level = "muted"
        align_txt = "Needs calibrated map + fresh laser"
        if (self.map is not None and getattr(self.map, "calibrated", False)
                and pose is not None and self.map_path is not None):
            m = self.map
            px, py = m.world_to_pixel(pose[0], pose[1])
            in_bounds = 0.0 <= px < m.w and 0.0 <= py < m.h
            if not in_bounds:
                items.append(("Pose in map", "Robot pose is OUTSIDE the map image", "danger"))
            else:
                free = bool(m.free[int(round(py)), int(round(px))])
                if free:
                    items.append(("Pose in map", "Robot pose is in free space", "ok"))
                else:
                    items.append((
                        "Pose in map",
                        f"Robot pose lands in a non-free map cell (px={px:.1f}, py={py:.1f}) "
                        "- calibration/map mismatch?",
                        "warn",
                    ))
            if (laser_pts is not None and laser_age is not None
                    and laser_age <= 3.0 and laser_n >= 12):
                if not hasattr(m, "_studio_wall_dist"):
                    try:
                        m._studio_wall_dist = m._distance_to_dark(16.0)
                    except Exception:
                        m._studio_wall_dist = None
                wd = getattr(m, "_studio_wall_dist", None)
                if wd is not None:
                    try:
                        pxs = (laser_pts[:, 0] - m.origin_x) / m.resolution
                        pys = (m.origin_y - laser_pts[:, 1]) / m.resolution
                        cols = np.rint(pxs).astype(int)
                        rows = np.rint(pys).astype(int)
                        valid = ((cols >= 0) & (cols < m.w)
                                 & (rows >= 0) & (rows < m.h))
                        if int(valid.sum()) > 0:
                            d = wd[rows[valid], cols[valid]]
                            frac = float((d <= 2.5).mean())
                            align_txt = (
                                f"{frac * 100:.0f}% of {int(valid.sum())} scan points "
                                "within 2.5 px of map walls"
                            )
                            if frac >= 0.65:
                                align_level = "ok"
                                align_txt += " (GOOD)"
                            elif frac >= 0.35:
                                align_level = "warn"
                                align_txt += " (WEAK - check calibration/localization)"
                            else:
                                align_level = "danger"
                                align_txt += " (POOR - calibration or localization mismatch)"
                    except Exception:
                        pass
        items.append(("Scan alignment", align_txt, align_level))

        if self._jump_times:
            items.append(("Pose stability",
                           f"{len(self._jump_times)} jump(s) in last 15 s - check localization",
                           "warn"))
        else:
            items.append(("Pose stability", "No pose jumps detected",
                           "ok" if pose is not None else "muted"))

        estop_level = "muted"
        estop_val = None
        if self._http_battery is not None:
            b = self._http_battery[0]
            estop_val = b.get("emergencyButton")
            if str(estop_val) == "0":
                estop_level = "danger"
                items.append(("E-stop switch",
                               "EMERGENCY STOP REPORTED PRESSED (emergencyButton=0)",
                               "danger"))
            else:
                estop_level = "ok"
                items.append(("E-stop switch", f"released (emergencyButton={estop_val})", "ok"))
        else:
            items.append(("E-stop switch", "unknown (HTTP battery status unavailable)", "muted"))

        bat_level = "muted"
        if self._http_battery is not None:
            b = self._http_battery[0]
            try:
                val = int(b.get("battery"))
                if val <= 15:
                    bat_level = "danger"
                elif val <= 30:
                    bat_level = "warn"
                else:
                    bat_level = "ok"
                items.append((
                    "Battery",
                    f"{val}%  (chargeFlag={b.get('chargeFlag')})",
                    bat_level,
                ))
            except (TypeError, ValueError):
                items.append(("Battery", "unknown value", "warn"))
        else:
            items.append(("Battery", "unknown (no data)", "muted"))

        if not self.lidar_enabled:
            items.append(("Front lidar (serial)",
                           "DISABLED - obstacle stopping off", "warn"))
        elif self.lidar_distance is None:
            items.append(("Front lidar (serial)", "NO DATA yet - waiting...", "warn"))
        elif now - self.lidar_last_time > self.lidar_stale_s:
            items.append((
                "Front lidar (serial)",
                f"STALE (last {now - self.lidar_last_time:.1f} s ago) - "
                "obstacle prevention inactive",
                "warn",
            ))
        else:
            d = self.lidar_distance
            blocked = d < self.obstacle_distance
            items.append((
                "Front lidar (serial)",
                f"{d:.2f} m (stop below {self.obstacle_distance:.2f} m) - "
                + ("OBSTACLE AHEAD" if blocked else "clear"),
                "warn" if blocked else "ok",
            ))

        sig = tuple(items)
        if sig != self._health_sig:
            self._health_sig = sig
            for key, text, level in items:
                lbl = self.health_rows.get(key)
                if lbl is None:
                    continue
                lbl.setText(text)
                lbl.setStyleSheet(
                    f"color:{LEVEL_COLORS.get(level, MUTED)}; background:transparent;"
                )

        # overall localization status pill
        if estop_level == "danger":
            overall, olvl = "E-STOP PRESSED", "danger"
        elif not http_ok and not serial_ok:
            overall, olvl = "OFFLINE", "danger"
        elif pose is None:
            overall, olvl = "LOCALIZATION: LOST", "danger"
        elif (map_match_level == "danger"
              or (self.map is not None and getattr(self.map, "calibrated", False)
                  and any(k == "Pose in map" and lv == "danger" for k, _, lv in items))):
            overall, olvl = "LOCALIZATION: CHECK MAP", "danger"
        elif align_level == "danger":
            overall, olvl = "LOCALIZATION: POOR", "danger"
        elif (align_level in ("warn", "muted") or self._jump_times
              or map_match_level == "warn"
              or (self.map is not None and any(
                  k == "Pose in map" and lv == "warn" for k, _, lv in items))):
            overall, olvl = "LOCALIZATION: WEAK", "warn"
        elif not http_ok:
            overall, olvl = "HTTP OFFLINE (serial only)", "warn"
        else:
            overall, olvl = "LOCALIZATION: OK", "ok"
        color = LEVEL_COLORS.get(olvl, MUTED)
        self.lbl_health_top.setText(overall)
        self.lbl_health_top.setStyleSheet(
            f"color:{TEXT if olvl != 'ok' else '#052e16'}; "
            f"background:{color if olvl in ('ok', 'warn', 'danger') else PANEL}; "
            f"border-radius:10px; padding:4px 10px; font-weight:bold;"
        )

        # robot tab telemetry lines
        if hasattr(self, "lbl_pose_detail"):
            if pose is None:
                self.lbl_pose_detail.setText("Pose: -- (no fresh pose)")
            else:
                self.lbl_pose_detail.setText(
                    f"Pose: x={pose[0]:.3f}  y={pose[1]:.3f}  "
                    f"heading={math.degrees(pose[2]):.1f}°  ({pose_source}, {pose_age:.1f} s)"
                )
            if laser_age is None:
                self.lbl_laser_detail.setText("Laser: -- (no HTTP laser yet)")
            else:
                self.lbl_laser_detail.setText(
                    f"Laser: {laser_n} world points  age {laser_age:.1f} s"
                )
            if self._http_speed is not None:
                sp = self._http_speed[0]
                self.lbl_speed_detail.setText(
                    f"Speed: vx={float(sp.get('vx', 0.0)):.3f} m/s  "
                    f"vth={float(sp.get('vth', 0.0)):.2f} deg/s"
                )
            else:
                self.lbl_speed_detail.setText("Speed: --")
            if self._http_battery is not None:
                b = self._http_battery[0]
                self.lbl_battery_detail.setText(
                    f"Battery: {b.get('battery')}%  chargeFlag={b.get('chargeFlag')}  "
                    f"emergencyButton={b.get('emergencyButton')}"
                )
            else:
                self.lbl_battery_detail.setText("Battery: --")
            if name or alias:
                self.lbl_current_map_detail.setText(
                    f"Current map: {alias or '(no alias)'}  [{name or '?'}]"
                )
            else:
                self.lbl_current_map_detail.setText("Current map: --")
            if self.lidar_distance is None or not self.lidar_enabled:
                self.lbl_lidar_front.setText(
                    "Front lidar: disabled" if not self.lidar_enabled
                    else "Front lidar: -- (waiting for laser[d] frame)"
                )
                self.lbl_lidar_front.setStyleSheet(
                    f"color:{WARN if self.lidar_enabled else MUTED};"
                )
            else:
                age = now - self.lidar_last_time
                stale = age > self.lidar_stale_s
                self.lbl_lidar_front.setText(
                    f"Front lidar: {self.lidar_distance:.2f} m  "
                    f"(age {age:.1f} s{', STALE' if stale else ''})"
                )
                self.lbl_lidar_front.setStyleSheet(
                    f"color:{WARN if stale or self.lidar_distance < self.obstacle_distance else ACCENT};"
                )
            if hasattr(self, "lbl_reloc_pose"):
                if pose is None:
                    self.lbl_reloc_pose.setText("Pose: --")
                else:
                    self.lbl_reloc_pose.setText(
                        f"Pose: x={pose[0]:.3f}  y={pose[1]:.3f}  "
                        f"heading={math.degrees(pose[2]):.1f}° "
                        f"(theta={pose[2]:.3f} rad)"
                    )
        self._update_drive_banner()

    def _update_drive_banner(self) -> None:
        if not hasattr(self, "banner"):
            return
        if not self.lidar_enabled:
            self.banner.setText("OBSTACLE PREVENTION OFF (lidar disabled)")
            self.banner.setStyleSheet(
                f"background:{PANEL}; color:{MUTED}; border-radius:4px; padding:5px;"
            )
            return
        now = time.time()
        if self.lidar_distance is None:
            self.banner.setText(
                "OBSTACLE PREVENTION ON - waiting for lidar front distance..."
            )
            self.banner.setStyleSheet(
                f"background:{PANEL}; color:{WARN}; border-radius:4px; padding:5px;"
            )
            return
        if now - self.lidar_last_time > self.lidar_stale_s:
            self.banner.setText(
                "LIDAR NO DATA (stale) - obstacle prevention inactive"
            )
            self.banner.setStyleSheet(
                f"background:{PANEL}; color:{WARN}; border-radius:4px; padding:5px;"
            )
            return
        d = self.lidar_distance
        if d < self.obstacle_distance:
            self.banner.setText(
                f"OBSTACLE AHEAD  {d:.2f} m  -  FORWARD BLOCKED  "
                f"(auto-stop below {self.obstacle_distance:.2f} m)"
            )
            self.banner.setStyleSheet(
                "background:#7f1d1d; color:#ffffff; border-radius:4px; "
                "padding:5px; font-weight:bold;"
            )
        else:
            self.banner.setText(
                f"OBSTACLE PREVENTION ON  -  front {d:.2f} m  -  straight forward "
                f"stops below {self.obstacle_distance:.2f} m (turn to steer)"
            )
            self.banner.setStyleSheet(
                "background:#052e16; color:#86efac; border-radius:4px; padding:5px;"
            )

    def _on_tab_changed(self, _index: int) -> None:
        if self.pressed:
            self.pressed.clear()
            if not self._active:
                self._robot_stop()

    def _on_speed_changed(self, value: int) -> None:
        self.speed = int(clamp(value, 1, 100))
        if hasattr(self, "lbl_speed_value"):
            self.lbl_speed_value.setText(f"{self.speed}%")
        if self.pressed and not self._active:
            self._manual_apply()

    def _on_lidar_toggle(self, checked: bool) -> None:
        self.lidar_enabled = bool(checked)
        self.nav.lidar_enabled = self.lidar_enabled
        self.chk_lidar.setText(
            "LiDAR obstacle stopping" if checked else "LiDAR obstacle stopping (OFF)"
        )
        if self.serial.connected:
            self.serial.send("switch_lidar[on]" if checked else "switch_lidar[off]")
        self._update_drive_banner()
        self._health_sig = None
        self._set_status(
            "LiDAR obstacle stopping enabled." if checked
            else "WARNING: LiDAR obstacle stopping disabled.", 
            "ok" if checked else "warn",
        )

    def _on_invert_toggle(self, checked: bool) -> None:
        self.invert_turn = bool(checked)
        self.nav.invert_turn = self.invert_turn
        if self.pressed and not self._active:
            self._manual_apply()

    def _on_obstacle_distance_changed(self, value: float) -> None:
        self.obstacle_distance = max(0.05, float(value))
        self.nav.obstacle_distance = self.obstacle_distance
        self._update_drive_banner()

    # ------------------------------------------------------------------ #
    # Generic background calls
    # ------------------------------------------------------------------ #
    def _thread_call(self, label: str, fn, on_ok) -> None:
        def worker() -> None:
            try:
                res = fn()
            except Exception as exc:
                msg = f"{label} failed: {type(exc).__name__}: {exc}"

                def fail_cb(m=msg):
                    self._op_fail(label, m)
                self.events.put(("callback", fail_cb))
                return

            def ok_cb(r=res):
                try:
                    on_ok(r)
                except Exception as exc:
                    self._log(f"{label} handler error: {type(exc).__name__}: {exc}")
            self.events.put(("callback", ok_cb))
        threading.Thread(target=worker, daemon=True).start()

    def _op_fail(self, label: str, msg: str) -> None:
        self._log(msg)
        self._set_status(msg, "danger")
        if label in ("robot map list", "apply map", "rename map", "trash map",
                     "import map"):
            self.lbl_map_op.setText(msg)
            self.lbl_map_op.setStyleSheet(f"color:{DANGER};")
        elif label in ("relocalize absolute", "relocalize pose"):
            self._reloc_status(msg, "danger")
        elif label in ("save map",):
            self._set_mapping_status(msg, "danger")

    def _reloc_status(self, text: str, level: str = "muted") -> None:
        if hasattr(self, "lbl_reloc_status"):
            color = LEVEL_COLORS.get(level, MUTED)
            self.lbl_reloc_status.setText(text)
            self.lbl_reloc_status.setStyleSheet(f"color:{color};")

    # ------------------------------------------------------------------ #
    # Robot map catalog
    # ------------------------------------------------------------------ #
    def _refresh_robot_map_list_async(self, quiet: bool = True) -> None:
        host = self.host

        def fn():
            cli = RobotClient(host)
            try:
                return cli.get_map_list()
            finally:
                cli.close()

        def ok(items):
            self._robot_maps = list(items)
            self._update_robot_map_list()
            if not quiet:
                self._set_status(
                    f"Robot map list refreshed: {len(self._robot_maps)} maps.", "ok"
                )
                self._log(f"Robot map list: {len(self._robot_maps)} maps")

        self._thread_call("robot map list", fn, ok)

    def _update_robot_map_list(self) -> None:
        if not hasattr(self, "robot_map_list"):
            return
        current_name, current_alias = self._current_map_info[0], self._current_map_info[1]
        self.robot_map_list.blockSignals(True)
        self.robot_map_list.clear()
        selected_row = -1
        for i, m in enumerate(self._robot_maps):
            name = str(m.get("name") or "")
            alias = str(m.get("alias") or "")
            label = f"{alias}  ({name})" if alias else name
            item = QtWidgets.QListWidgetItem(label)
            item.setData(QtCore.Qt.ItemDataRole.UserRole, {"name": name, "alias": alias})
            self.robot_map_list.addItem(item)
            is_current = bool(
                (current_name and name == current_name)
                or (current_alias and alias and alias == current_alias)
            )
            if is_current:
                item.setForeground(QtGui.QColor(ACCENT))
                item.setText(label + "   ← current")
                selected_row = i
        if selected_row >= 0:
            self.robot_map_list.setCurrentRow(selected_row)
        self.robot_map_list.blockSignals(False)

    def _update_robot_map_list_selection(self) -> None:
        if not hasattr(self, "robot_map_list") or self.robot_map_list.count() == 0:
            return
        if self._current_map_info[0] or self._current_map_info[1]:
            self._update_robot_map_list()

    def _selected_robot_map(self) -> Optional[tuple[str, str]]:
        if not hasattr(self, "robot_map_list"):
            return None
        item = self.robot_map_list.currentItem()
        if item is None:
            return None
        data = item.data(QtCore.Qt.ItemDataRole.UserRole)
        if isinstance(data, dict) and data.get("name"):
            return str(data["name"]), str(data.get("alias") or "")
        return None

    def _download_current_map_clicked(self) -> None:
        self._refresh_current_map_async(select_after=True, quiet=False)

    def _download_selected_map(self) -> None:
        sel = self._selected_robot_map()
        if sel is None:
            self.lbl_map_op.setText("Select a robot map in the list first.")
            self.lbl_map_op.setStyleSheet(f"color:{WARN};")
            return
        name, alias = sel
        self._download_map_by_id_async(name, alias, select_after=True, quiet=False)

    def _download_map_by_id_async(self, name: str, alias: str = "",
                                  select_after: bool = True,
                                  quiet: bool = False) -> None:
        if self._map_fetch_busy:
            self._set_status("A map download is already in progress...", "warn")
            return
        self._map_fetch_busy = True
        host = self.host
        self.lbl_map_op.setText(f"Downloading map {alias or name} ...")
        self.lbl_map_op.setStyleSheet(f"color:{INFO};")

        def worker() -> None:
            cli = RobotClient(host)
            try:
                data = cli.export_map(name)
            except Exception as exc:
                self.events.put(("map_fetch_done", False, {
                    "error": f"{type(exc).__name__}: {exc}",
                    "quiet": quiet,
                }))
            else:
                self.events.put(("map_fetch_done", True, {
                    "name": name, "alias": alias, "data": data,
                    "quiet": quiet, "select_after": select_after,
                }))
            finally:
                cli.close()
        threading.Thread(target=worker, daemon=True).start()

    def _refresh_current_map_async(self, select_after: bool = False,
                                   quiet: bool = True) -> None:
        if self._map_fetch_busy:
            return
        self._map_fetch_busy = True
        host = self.host
        if not quiet:
            self.lbl_map_op.setText("Downloading robot current map...")
            self.lbl_map_op.setStyleSheet(f"color:{INFO};")

        def worker() -> None:
            cli = RobotClient(host)
            try:
                cm = cli.get_current_map()
                name = str(cm.get("name") or cm.get("alias") or "")
                if not name:
                    raise RuntimeError("robot reports no current map")
                alias = str(cm.get("alias") or "")
                data = cli.export_map(name)
            except Exception as exc:
                self.events.put(("map_fetch_done", False, {
                    "error": f"{type(exc).__name__}: {exc}",
                    "quiet": quiet,
                }))
            else:
                self.events.put(("map_fetch_done", True, {
                    "name": name, "alias": alias, "data": data,
                    "quiet": quiet, "select_after": select_after,
                }))
            finally:
                cli.close()
        threading.Thread(target=worker, daemon=True).start()

    def _on_map_fetch_done(self, ok: bool, info: dict) -> None:
        self._map_fetch_busy = False
        if not ok:
            msg = f"Map download failed: {info.get('error', 'unknown error')}"
            if not info.get("quiet", False):
                self._set_status(msg, "danger")
                self._log(msg)
                if hasattr(self, "lbl_map_op"):
                    self.lbl_map_op.setText(msg)
                    self.lbl_map_op.setStyleSheet(f"color:{DANGER};")
            return
        self._handle_map_fetched(info)

    def _handle_map_fetched(self, info: dict) -> None:
        name = str(info["name"])
        alias = str(info.get("alias") or "")
        data: bytes = info["data"]
        select_after = bool(info.get("select_after", False))
        quiet = bool(info.get("quiet", False))
        try:
            path = self.map_store.save_map(name, data, alias)
        except Exception as exc:
            self._set_status(f"Could not save downloaded map: {exc}", "danger")
            return
        self._refresh_local_map_combo(keep_stem=self._current_stem())
        loaded_path = self.map_path.resolve() if self.map_path is not None else None
        new_path = path.resolve()
        same_path = loaded_path is not None and loaded_path == new_path
        is_exploring = self.nav.active and self.nav.mode == "explore"
        stem = self.map_path.stem if self.map_path is not None else ""
        same_current = bool(
            same_path or (self.map_path is not None
                          and self.map_store.match_current(stem, name, alias))
            or stem == safe_stem(name)
        )
        pretty = alias or name
        if same_path and is_exploring:
            # Live map refresh during exploration: keep calibration sidecar.
            try:
                new_map = NavMap(str(path))
            except Exception as exc:
                self._log(f"Map refresh failed to load: {exc}")
                return
            self._set_loaded_map(
                new_map, path, preserve_waypoints=True,
                preserve_trajectory=True, refit=False,
            )
            self.nav.note_map_changed()
            try:
                cov = new_map.coverage()
                self._set_status(
                    f"Live map refreshed: free {cov['free_pct']:.1f}% / "
                    f"unknown {cov['unknown_pct']:.1f}% "
                    f"({'calibrated' if new_map.calibrated else 'NEEDS CALIBRATION'})",
                    "info",
                )
            except Exception:
                pass
            if not getattr(new_map, "calibrated", False):
                self._maybe_auto_calibrate(force=True)
            return

        should_load = (
            select_after or self.map is None or is_exploring or same_current
        )
        if not should_load:
            if not quiet:
                msg = f"Saved robot map {pretty} to {path.name}"
                self._set_status(msg, "ok")
                self._log(msg)
                if hasattr(self, "lbl_map_op"):
                    self.lbl_map_op.setText(msg)
                    self.lbl_map_op.setStyleSheet(f"color:{ACCENT};")
            return

        if is_exploring and not same_path and self.map is not None and getattr(
                self.map, "calibrated", False):
            # Current map id changed while exploring: carry calibration over.
            try:
                calib = {
                    "resolution": self.map.resolution,
                    "origin_x": self.map.origin_x,
                    "origin_y": self.map.origin_y,
                    "map": os.path.basename(str(path)),
                }
                sidecar = Path(str(path)[:-4] + ".calib.json") if str(path).lower().endswith(".png") else path.with_suffix(".calib.json")
                sidecar.write_text(json.dumps(calib, indent=2), encoding="utf-8")
            except Exception:
                pass
        try:
            new_map = NavMap(str(path))
        except Exception as exc:
            self._set_status(f"Could not open downloaded map {path.name}: {exc}", "danger")
            return
        preserving = bool(same_path or is_exploring)
        self._set_loaded_map(
            new_map, path,
            preserve_waypoints=preserving,
            preserve_trajectory=preserving,
            refit=not preserving,
        )
        if is_exploring:
            self.nav.note_map_changed()
            if not getattr(new_map, "calibrated", False):
                self._maybe_auto_calibrate(force=True)
        if same_path and not select_after:
            # silent background refresh of the loaded current map
            pass
        else:
            msg = f"Downloaded map {pretty} → {path.name}"
            self._log(msg)
            if hasattr(self, "lbl_map_op"):
                self.lbl_map_op.setText(msg)
                self.lbl_map_op.setStyleSheet(f"color:{ACCENT};")
            if not quiet or select_after:
                self._set_status(msg, "ok")
            if not getattr(new_map, "calibrated", False):
                self._maybe_auto_calibrate()
            else:
                self._update_health()

    # ------------------------------------------------------------------ #
    # Local maps
    # ------------------------------------------------------------------ #
    def _current_stem(self) -> str:
        return self.map_path.stem if self.map_path is not None else ""

    def _refresh_local_map_combo(self, keep_stem: Optional[str] = None) -> None:
        if not hasattr(self, "local_map_combo"):
            return
        keep = keep_stem if keep_stem is not None else self._current_stem()
        self.local_map_combo.blockSignals(True)
        self.local_map_combo.clear()
        maps = self.map_store.local_maps()
        selected = -1
        for i, m in enumerate(maps):
            label = (
                f"{m['alias']}  [{m['stem']}]" if m["alias"] and m["alias"] != m["stem"]
                else m["stem"]
            )
            self.local_map_combo.addItem(label, str(m["path"]))
            if keep and m["stem"] == keep:
                selected = i
        if selected >= 0:
            self.local_map_combo.setCurrentIndex(selected)
        elif maps:
            self.local_map_combo.setCurrentIndex(0)
        self.local_map_combo.blockSignals(False)

    def _local_map_combo_activated(self, _index: int) -> None:
        self._load_selected_local_map()

    def _load_selected_local_map(self) -> None:
        path = self.local_map_combo.currentData()
        if not path:
            self._set_status("No local map selected.", "warn")
            return
        self._load_local_map(Path(path))

    def _reload_current_map(self) -> None:
        if self.map_path is None:
            self._set_status("No local map loaded.", "warn")
            return
        self._load_local_map(self.map_path)

    def _load_local_map(self, path: Path, announce: bool = True) -> bool:
        if self._active:
            self._set_status("Stop navigation / exploration before switching maps.", "warn")
            return False
        if NavMap is None:
            self._set_status("reeman_nav could not be imported: " + NAV_IMPORT_ERROR, "danger")
            return False
        try:
            new_map = NavMap(str(path))
        except Exception as exc:
            self._set_status(f"Could not load map {Path(path).name}: {exc}", "danger")
            return False
        self._set_loaded_map(new_map, Path(path))
        self._auto_calib_tried.discard(Path(path).stem)
        stem = Path(path).stem
        name, alias, _ = self._current_map_info
        if announce:
            msg = f"Loaded local map {self.map_store.display_name(stem)}"
            if not getattr(new_map, "calibrated", False):
                msg += " (not calibrated)"
            self._set_status(msg, "ok" if getattr(new_map, "calibrated", False) else "warn")
            self._log(msg)
        if not getattr(new_map, "calibrated", False):
            self._maybe_auto_calibrate()
        return True

    def _set_loaded_map(self, new_map, path: Path, *,
                        preserve_waypoints: bool = False,
                        preserve_trajectory: bool = False,
                        refit: bool = True) -> None:
        self.map = new_map
        self.map_path = Path(path)
        self._map_rev += 1
        self._frontier_rev = -1
        self._frontier_min_cells_used = -1
        if not preserve_trajectory:
            self.trajectory = []
            self._last_traj_pose = None
        if not preserve_waypoints:
            data = load_routes(self.map_path)
            self.routes = dict(data.get("routes") or {})
            self.waypoints = [dict(p) for p in data.get("active") or []]
        if hasattr(self, "wp_list"):
            self._refresh_waypoint_ui()
            self._refresh_route_ui()
        self.preview_path = []
        self._apply_map_image(refit=refit)
        self._update_calib_ui_from_map()
        self._refresh_local_map_combo(keep_stem=self.map_path.stem)
        self._update_map_labels()
        self._update_task_buttons()
        self._dirty = True
        if self.map_path is not None and preserve_waypoints:
            self._save_routes_now()

    def _apply_map_image(self, refit: bool = True) -> None:
        if not hasattr(self, "map_img"):
            return
        if self.map is None:
            self.map_img.clear()
            self.uncal_text.setVisible(False)
            return
        m = self.map
        rgb = np.asarray(m.image)
        self.map_img.setImage(rgb, autoLevels=False, levels=(0, 255))
        if getattr(m, "calibrated", False):
            tr = QtGui.QTransform()
            tr.translate(float(m.origin_x), float(m.origin_y))
            tr.scale(float(m.resolution), -float(m.resolution))
            self.map_img.setTransform(tr)
            was_world = self._view_world
            self.plot.invertY(False)
            self.plot.setLabel("bottom", "x (m)")
            self.plot.setLabel("left", "y (m)")
            self._view_world = True
            if refit or not was_world:
                self._fit_view()
        else:
            self.map_img.setTransform(QtGui.QTransform())
            self.plot.invertY(True)
            self.plot.setLabel("bottom", "pixel x")
            self.plot.setLabel("left", "pixel y")
            self._view_world = False
            self.preview_path = []
            if refit:
                self._fit_view()

    def _fit_view(self) -> None:
        if self.map is None:
            return
        m = self.map
        if getattr(m, "calibrated", False) and self._view_world:
            try:
                x0, x1, y0, y1 = m.world_span()
            except Exception:
                return
            self.plot.setRange(xRange=(x0, x1), yRange=(y0, y1), padding=0.02)
        else:
            self.plot.setRange(xRange=(0, m.w), yRange=(0, m.h), padding=0.02)

    def _center_on_robot(self) -> None:
        if self.map is None or not getattr(self.map, "calibrated", False):
            return
        pose = self._get_pose()
        if pose is None:
            return
        x, y, _ = pose
        self.plot.setRange(
            xRange=(x - 2.5, x + 2.5), yRange=(y - 2.5, y + 2.5), padding=0.0
        )

    def _on_frontier_toggle(self, checked: bool) -> None:
        self._frontier_show = bool(checked)
        self._frontier_rev = -1
        self._dirty = True

    def _update_map_labels(self) -> None:
        if not hasattr(self, "lbl_robot_current"):
            return
        name, alias, _ = self._current_map_info
        if name or alias:
            self.lbl_robot_current.setText(
                f"Robot current map: {alias or '(no alias)'}  [{name or '?'}]"
            )
            self.lbl_robot_current.setStyleSheet(f"color:{TEXT};")
        else:
            self.lbl_robot_current.setText(
                "Robot current map: unknown (HTTP offline or not polled yet)"
            )
            self.lbl_robot_current.setStyleSheet(f"color:{MUTED};")
        if self.map_path is None:
            if hasattr(self, "lbl_local_map_info"):
                self.lbl_local_map_info.setText("No local map loaded.")
                self.lbl_local_map_info.setStyleSheet(f"color:{MUTED};")
            return
        stem = self.map_path.stem
        m = self.map
        if m is None:
            return
        calib = getattr(m, "calibrated", False)
        matches = bool(
            (name or alias) and self.map_store.match_current(stem, name, alias)
        )
        self.lbl_local_map_info.setText(
            f"Loaded: {self.map_store.display_name(stem)}\n"
            f"image: {m.w} × {m.h} px   ·   "
            + (
                f"calibrated: res={m.resolution:.5f} m/px, "
                f"origin=({m.origin_x:.3f}, {m.origin_y:.3f})"
                if calib else "NOT calibrated"
            )
            + f"\nmap match: "
            + ("MATCHES robot current map" if matches else
               ("robot map unknown" if not (name or alias) else "NOT robot's current map"))
        )
        self.lbl_local_map_info.setStyleSheet(
            f"color:{ACCENT if matches else (WARN if not (name or alias) else DANGER)};"
        )

    # ------------------------------------------------------------------ #
    # Map operations (apply / rename / trash / import)
    # ------------------------------------------------------------------ #
    def _map_op_busy_check(self) -> bool:
        if self._active:
            self._set_status("Stop navigation / exploration before map operations.", "warn")
            return True
        return False

    def _apply_selected_map(self) -> None:
        if self._map_op_busy_check():
            return
        sel = self._selected_robot_map()
        if sel is None:
            self.lbl_map_op.setText("Select a robot map first.")
            self.lbl_map_op.setStyleSheet(f"color:{WARN};")
            return
        name, alias = sel
        label = alias or name
        ans = QtWidgets.QMessageBox.question(
            self,
            "Apply map on robot",
            f"Switch the robot to map '{label}'?\n\n"
            "IMPORTANT: After switching, the robot relocates to the charging pile "
            "position by default. Make sure the robot is stationary and ideally at "
            "the calibrated charging pile before continuing.",
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.No,
            QtWidgets.QMessageBox.StandardButton.No,
        )
        if ans != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        host = self.host
        self._set_status(f"Applying map '{label}' on robot...", "warn")
        self.lbl_map_op.setText(f"Applying map {label} ...")
        self.lbl_map_op.setStyleSheet(f"color:{INFO};")

        def fn():
            cli = RobotClient(host)
            try:
                return cli.apply_map(name)
            finally:
                cli.close()

        def ok(res) -> None:
            msg = f"apply_map accepted for '{label}'. Robot relocates to the charging pile; wait for localization."
            self._set_status(msg, "ok")
            self._log(f"apply_map({name}) -> {res}")
            self.lbl_map_op.setText(msg)
            self.lbl_map_op.setStyleSheet(f"color:{ACCENT};")
            # Force current-map refresh on next poll and reload list
            self._current_map_info = ("", "", 0.0)
            self._refresh_robot_map_list_async(quiet=True)
        self._thread_call("apply map", fn, ok)

    def _rename_selected_map(self) -> None:
        if self._map_op_busy_check():
            return
        sel = self._selected_robot_map()
        if sel is None:
            self.lbl_map_op.setText("Select a robot map first.")
            self.lbl_map_op.setStyleSheet(f"color:{WARN};")
            return
        name, alias = sel
        text, ok = QtWidgets.QInputDialog.getText(
            self, "Rename map alias",
            f"New alias for map {name}:",
            text=alias,
        )
        if not ok:
            return
        alias_new = text.strip()
        host = self.host

        def fn():
            cli = RobotClient(host)
            try:
                return cli.rename_map(name, alias_new)
            finally:
                cli.close()

        def done(res) -> None:
            msg = f"Renamed map {name} -> alias '{alias_new}'."
            self._set_status(msg, "ok")
            self._log(f"rename_map({name}, {alias_new}) -> {res}")
            self.lbl_map_op.setText(msg)
            self.lbl_map_op.setStyleSheet(f"color:{ACCENT};")
            self.map_store.update_alias_for_map_id(name, alias_new)
            self._refresh_local_map_combo(keep_stem=self._current_stem())
            self._refresh_robot_map_list_async(quiet=True)
            self._update_map_labels()
        self._thread_call("rename map", fn, done)

    def _trash_selected_map(self) -> None:
        if self._map_op_busy_check():
            return
        sel = self._selected_robot_map()
        if sel is None:
            self.lbl_map_op.setText("Select a robot map first.")
            self.lbl_map_op.setStyleSheet(f"color:{WARN};")
            return
        name, alias = sel
        label = alias or name
        cur_name, cur_alias, _ = self._current_map_info
        if name and (name == cur_name or (alias and alias == cur_alias)):
            self.lbl_map_op.setText("Cannot move the robot's current map to trash.")
            self.lbl_map_op.setStyleSheet(f"color:{DANGER};")
            return
        ans = QtWidgets.QMessageBox.question(
            self, "Move map to trash",
            f"Move map '{label}' to the robot's recycle bin?\n\n"
            "It stays in the recycle bin for 30 days. The current map cannot be trashed.",
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.No,
            QtWidgets.QMessageBox.StandardButton.No,
        )
        if ans != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        host = self.host

        def fn():
            cli = RobotClient(host)
            try:
                return cli.trash_map(name)
            finally:
                cli.close()

        def done(res) -> None:
            msg = f"Moved map '{label}' to robot trash."
            self._set_status(msg, "ok")
            self._log(f"trash_map({name}) -> {res}")
            self.lbl_map_op.setText(msg)
            self.lbl_map_op.setStyleSheet(f"color:{ACCENT};")
            self._refresh_robot_map_list_async(quiet=True)
        self._thread_call("trash map", fn, done)

    def _import_map_to_robot(self) -> None:
        if self._map_op_busy_check():
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Import map PNG to robot", str(MAP_DIR), "PNG images (*.png)"
        )
        if not path:
            return
        host = self.host
        self.lbl_map_op.setText(f"Uploading {os.path.basename(path)} ...")
        self.lbl_map_op.setStyleSheet(f"color:{INFO};")

        def fn():
            cli = RobotClient(host)
            try:
                return cli.import_map(path)
            finally:
                cli.close()

        def ok(res) -> None:
            msg = f"Imported map {os.path.basename(path)} to robot."
            self._set_status(msg, "ok")
            self._log(f"import_map({path}) -> {res}")
            self.lbl_map_op.setText(msg)
            self.lbl_map_op.setStyleSheet(f"color:{ACCENT};")
            self._refresh_robot_map_list_async(quiet=True)
        self._thread_call("import map", fn, ok)

    # ------------------------------------------------------------------ #
    # Calibration
    # ------------------------------------------------------------------ #
    def _update_calib_status(self, text: str, level: str = "muted") -> None:
        if hasattr(self, "lbl_calib_status"):
            color = LEVEL_COLORS.get(level, MUTED)
            self.lbl_calib_status.setText(text)
            self.lbl_calib_status.setStyleSheet(f"color:{color};")

    def _update_calib_ui_from_map(self) -> None:
        if not hasattr(self, "spin_res"):
            return
        if self.map is None:
            return
        if getattr(self.map, "calibrated", False):
            self.spin_res.setValue(float(self.map.resolution))
            self.spin_ox.setValue(float(self.map.origin_x))
            self.spin_oy.setValue(float(self.map.origin_y))
            self._update_calib_status(
                "Calibrated and ready for waypoints / exploration.", "ok"
            )
        else:
            self._update_calib_status(
                "Map is NOT calibrated. Enter calibration or use Auto-calibrate "
                "(needs the robot's current map online).",
                "warn",
            )

    def apply_manual_calibration(self) -> None:
        if self.map is None:
            self._update_calib_status("Load a map first.", "warn")
            return
        try:
            res = float(self.spin_res.value())
            ox = float(self.spin_ox.value())
            oy = float(self.spin_oy.value())
            if res <= 0:
                raise ValueError("resolution must be > 0")
            self.map.set_calibration(res, ox, oy, save=True)
        except Exception as exc:
            self._update_calib_status(f"Invalid calibration: {exc}", "danger")
            return
        self._map_rev += 1
        self._frontier_rev = -1
        self._auto_calib_tried.discard(self._current_stem())
        self._apply_map_image()
        self._update_calib_ui_from_map()
        self._update_calib_status(
            "Manual calibration applied and saved to sidecar.", "ok"
        )
        self._set_status(
            "Manual calibration applied. Check scan alignment and robot pose in health.",
            "ok",
        )
        self._log(f"Manual calibration: res={res}, origin=({ox}, {oy})")
        self._health_sig = None
        self._dirty = True
        if self.nav.active:
            self.nav.note_map_changed()

    def auto_calibrate_now(self, *_args) -> None:
        if self.map is None:
            self._update_calib_status("Load a map first.", "warn")
            return
        if self._auto_calib_busy:
            self._update_calib_status("Auto-calibration already running...", "warn")
            return
        if not self._http_connected():
            self._update_calib_status(
                "HTTP robot connection required for live pose + laser.", "danger"
            )
            return
        name, alias, _ = self._current_map_info
        stem = self._current_stem()
        if (name or alias) and not self.map_store.match_current(stem, name, alias):
            self._update_calib_status(
                "Auto-calibrate needs the robot's CURRENT map loaded. Download the "
                "current map or switch to the matching local map first.",
                "warn",
            )
            return
        pose = self._get_pose()
        if pose is None or self._http_laser is None or len(self._http_laser[0]) < 12:
            self._update_calib_status(
                "Waiting for live pose + laser scan from the robot...", "warn"
            )
            return
        self._auto_calib_tried.discard(stem)
        self._maybe_auto_calibrate(force=True)

    def _maybe_auto_calibrate(self, force: bool = False) -> None:
        if (self.map is None or self.map_path is None
                or self._auto_calib_busy or NavMap is None):
            return
        if getattr(self.map, "calibrated", False) and not force:
            return
        if not self._http_connected():
            return
        name, alias, _ = self._current_map_info
        if not (name or alias):
            return
        stem = self._current_stem()
        if not self.map_store.match_current(stem, name, alias):
            if force:
                self._update_calib_status(
                    "Loaded map is not the robot's current map - cannot auto-calibrate.",
                    "warn",
                )
            return
        if not force and stem in self._auto_calib_tried:
            return
        pose = self._get_pose()
        laser = self._http_laser
        if pose is None or laser is None or len(laser[0]) < 12:
            return
        self._auto_calib_tried.add(stem)
        self._auto_calib_busy = True
        map_obj = self.map
        map_path = str(self.map_path)
        pose_xyz = (float(pose[0]), float(pose[1]), float(pose[2]))
        pts = np.array(laser[0], dtype=np.float64, copy=True)

        def worker() -> None:
            try:
                fit = map_obj.calibrate(pose_xyz, pts)
            except Exception as exc:
                self.events.put(("calib_done", False, {
                    "error": f"{type(exc).__name__}: {exc}",
                    "path": map_path,
                    "stale": False,
                }))
            else:
                self.events.put(("calib_done", bool(fit), {
                    "fit": fit,
                    "path": map_path,
                    "stale": map_obj is not self.map,
                }))
        self._update_calib_status(
            "Auto-calibrating from live pose + laser scan (a few seconds)...", "warn"
        )
        threading.Thread(target=worker, daemon=True).start()

    def _on_calib_done(self, ok: bool, info: dict) -> None:
        self._auto_calib_busy = False
        if info.get("stale") or self.map is None or self.map_path is None \
                or str(self.map_path) != info.get("path"):
            return
        fit = info.get("fit")
        if not ok or not fit:
            msg = info.get("error") or (
                "Auto-calibration did not find a plausible fit. Try manually or "
                "move/rotate the robot slightly and try again."
            )
            self._update_calib_status(msg, "danger" if info.get("error") else "warn")
            self._log("Auto-calibration failed: " + msg)
            return
        try:
            self.map.set_calibration(
                fit["resolution"], fit["origin_x"], fit["origin_y"], save=True
            )
        except Exception as exc:
            self._update_calib_status(f"Could not apply calibration: {exc}", "danger")
            return
        self._map_rev += 1
        self._frontier_rev = -1
        self._apply_map_image()
        self._update_calib_ui_from_map()
        self._update_calib_status(
            f"Auto-calibrated: res={fit['resolution']:.5f} m/px, "
            f"origin_x={fit['origin_x']:.2f}, origin_y={fit['origin_y']:.2f}, "
            f"fit error={fit['score']:.2f} px. Saved to sidecar. Check that live "
            f"scan dots line up with the map walls.",
            "ok",
        )
        msg = (
            f"Auto-calibrated map: res={fit['resolution']:.4f} m/px, "
            f"origin=({fit['origin_x']:.2f}, {fit['origin_y']:.2f}), "
            f"fit error={fit['score']:.2f} px"
        )
        self._log(msg)
        self._set_status(msg, "ok")
        self._health_sig = None
        self._dirty = True
        if self.nav.active:
            self.nav.note_map_changed()

    def _update_coverage_label(self) -> None:
        if not hasattr(self, "lbl_coverage"):
            return
        if self.map is None:
            self.lbl_coverage.setText("Coverage: no local map loaded")
            self.lbl_explore_stats.setText("Coverage: --")
            return
        try:
            cov = self.map.coverage()
            text = (
                f"Coverage: free {cov['free_pct']:.1f}%  ·  "
                f"unknown {cov['unknown_pct']:.1f}%  ·  "
                f"walls {cov['wall_pct']:.1f}%  "
                f"({self.map.w}×{self.map.h} px)"
            )
            self.lbl_coverage.setText(text)
            frontier_n = len(self._frontier_cache) if self._frontier_rev == self._map_rev else 0
            self.lbl_explore_stats.setText(
                f"{text}\nFrontiers shown: {frontier_n}"
            )
        except Exception:
            pass

    # ------------------------------------------------------------------ #
    # Map click / cursor / export
    # ------------------------------------------------------------------ #
    def _on_mouse_moved(self, pos) -> None:
        if self.map is None or not hasattr(self, "lbl_cursor"):
            return
        try:
            if not self.plot.sceneBoundingRect().contains(pos):
                return
            mp = self.plot.getViewBox().mapSceneToView(pos)
        except Exception:
            return
        if self._view_world:
            self.lbl_cursor.setText(f"cursor: x={mp.x():.2f} m, y={mp.y():.2f} m")
        else:
            self.lbl_cursor.setText(f"cursor: px={mp.x():.1f}, py={mp.y():.1f}")

    def _on_plot_clicked(self, event) -> None:
        if self.map is None or not getattr(self.map, "calibrated", False) or not self._view_world:
            return
        if event.button() != QtCore.Qt.MouseButton.LeftButton:
            return
        try:
            mp = self.plot.getViewBox().mapSceneToView(event.scenePos())
            wx, wy = float(mp.x()), float(mp.y())
        except Exception:
            return
        if self._add_waypoint_mode:
            if self._active:
                self._set_status("Stop navigation / exploration before editing waypoints.", "warn")
                return
            self._add_waypoint_at(wx, wy)
        elif self._pick_reloc_mode:
            self.spin_rx.setValue(wx)
            self.spin_ry.setValue(wy)
            self.btn_pick_reloc.setChecked(False)
            self._rebuild_mode_flags()
            self._reloc_status(
                f"Picked ({wx:.2f}, {wy:.2f}). Set heading, then choose Reloc absolute/pose.",
                "info",
            )
        else:
            self._set_status(
                f"Map click: x={wx:.2f} m, y={wy:.2f} m. Enable 'Add at map click' "
                "to add a waypoint.",
                "muted",
            )

    def export_view_png(self) -> None:
        if self.map is None or self.map_path is None:
            self._set_status("Load a map first.", "warn")
            return
        default = str(self.map_path.with_name(self.map_path.stem + "_view.png"))
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Export map view PNG", default, "PNG images (*.png)"
        )
        if not path:
            return
        if not path.lower().endswith(".png"):
            path += ".png"
        try:
            exporter = ImageExporter(self.plot.getPlotItem())
            exporter.parameters()["width"] = 1600
            exporter.export(path)
            self._set_status(f"Exported map view to {path}", "ok")
            self._log(f"Exported map view: {path}")
        except Exception as exc:
            self._set_status(f"Export view failed: {type(exc).__name__}: {exc}", "danger")

    # ------------------------------------------------------------------ #
    # Manual teleoperation (serial only)
    # ------------------------------------------------------------------ #
    def _estop_pressed(self) -> bool:
        if self._http_battery is not None:
            b, ts = self._http_battery
            if time.time() - ts <= 10.0 and str(b.get("emergencyButton")) == "0":
                return True
        return False

    def _obstacle_in_front(self) -> bool:
        """True when fresh lidar says something is closer than the threshold.

        Also reports True while lidar data is missing/stale so that enabled
        obstacle stopping fails safe and blocks forward motion.
        """
        if not self.lidar_enabled:
            return False
        if self.lidar_distance is None:
            return True
        if time.time() - self.lidar_last_time > self.lidar_stale_s:
            return True
        return self.lidar_distance < self.obstacle_distance

    def _robot_move(self, cmd: str) -> bool:
        """Send a single-axis motion command; refuses combined motion."""
        m = re.match(r"^move\[(-?\d+),(-?\d+)\]$", str(cmd).strip())
        if not m:
            self._set_status(f"Refused malformed motion command: {cmd}", "danger")
            return False
        linear, angular = int(m.group(1)), int(m.group(2))
        if linear != 0 and angular != 0:
            self._set_status(
                f"Refused combined linear+angular motion command: {cmd}", "danger"
            )
            return False
        if not self.serial.connected:
            self._set_status("Serial not connected - motion disabled.", "danger")
            return False
        ok = self.serial.send(cmd)
        self._last_move_cmd = cmd
        self._last_motion_send = time.time()
        if hasattr(self, "lbl_cmd"):
            self.lbl_cmd.setText(f"last serial command: {cmd}")
        return ok

    def _robot_stop(self) -> bool:
        self._last_move_cmd = "move[0,0]"
        self._last_motion_send = time.time()
        if hasattr(self, "lbl_cmd"):
            self.lbl_cmd.setText("last serial command: move[0,0]")
        if not self.serial.connected:
            return False
        try:
            return self.serial.send("move[0,0]")
        except Exception:
            return False

    def _manual_apply(self) -> None:
        if self._active:
            return
        if not self.serial.connected:
            return
        if self._estop_pressed():
            self.pressed.clear()
            self._obstacle_blocked = False
            self._robot_stop()
            self._set_status(
                "EMERGENCY STOP reports pressed - motion blocked.", "danger"
            )
            return
        linear, angular = compute_teleop_command(
            self.pressed, float(self.speed), self.invert_turn
        )
        if linear > 0 and self._obstacle_in_front():
            linear = 0.0
            angular = 0.0
            self._obstacle_blocked = True
        else:
            self._obstacle_blocked = False
        if linear == 0 and angular == 0:
            self._robot_stop()
        else:
            cmd = f"move[{int(linear)},{int(angular)}]"
            self._robot_move(cmd)

    def _tele_button_press(self, key: str) -> None:
        if self._active:
            self._set_status(
                "Navigation / exploration is active - press STOP first.", "warn"
            )
            return
        if not self.serial.connected:
            self._set_status("Serial not connected - motion disabled.", "danger")
            return
        if self._estop_pressed():
            self._set_status(
                "EMERGENCY STOP reports pressed - motion blocked.", "danger"
            )
            return
        self.pressed.add(key)
        self._manual_apply()

    def _tele_button_release(self, key: str) -> None:
        if key in self.pressed:
            self.pressed.discard(key)
            if not self._active:
                self._manual_apply()

    # ------------------------------------------------------------------ #
    # Mapping mode (serial)
    # ------------------------------------------------------------------ #
    def start_mapping(self, *_args) -> None:
        if self.nav.active:
            self._set_status(
                "Stop navigation / exploration before switching mapping mode.", "warn"
            )
            return
        if not self.serial.connected:
            self._set_status("Serial not connected - cannot switch mapping mode.", "danger")
            return
        self.pressed.clear()
        self._robot_stop()
        self._saving_map = False
        self._mapping_pending = True
        self._set_mapping_status("Switching to mapping mode...", "warn")
        self.serial.send("model:mapping")
        self._log("Sent serial model:mapping")
        self._update_task_buttons()

    def save_map(self, *_args) -> None:
        if self.nav.active:
            self.nav.stop("Stopped for SAVE MAP.", "warn")
        self.pressed.clear()
        self._robot_stop()
        if not self.serial.connected:
            self._set_status("Serial not connected - cannot save map.", "danger")
            return
        if self.robot_mode != 2:
            self._set_mapping_status(
                "Not in mapping mode: click START MAPPING first.", "warn"
            )
            self._set_status(
                "Not in mapping mode: click START MAPPING first.", "warn"
            )
            self.serial.send("model:request")
            return
        self._saving_map = True
        self._mapping_save_started = time.time()
        self._mapping_pending = False
        self._set_mapping_status(
            "Saving map on robot (serial save_map)... waiting for robot to "
            "return to navigation mode.",
            "info",
        )
        self._set_status(
            "Saving map on robot... wait until robot returns to navigation mode.",
            "info",
        )
        self.serial.send("save_map")
        self._log("Sent serial save_map")
        self._update_task_buttons()

    # ------------------------------------------------------------------ #
    # Waypoints editor + persistent routes
    # ------------------------------------------------------------------ #
    def _refresh_waypoint_ui(self) -> None:
        if not hasattr(self, "wp_list"):
            return
        row = self.wp_list.currentRow()
        self.wp_list.blockSignals(True)
        self.wp_list.clear()
        for i, p in enumerate(self.waypoints):
            self.wp_list.addItem(
                f"{i + 1}. {p['name']}   ({p['x']:.2f}, {p['y']:.2f}) m"
            )
        if 0 <= row < self.wp_list.count():
            self.wp_list.setCurrentRow(row)
        self.wp_list.blockSignals(False)
        self._dirty = True
        self._wp_text_sig = None

    def _refresh_route_ui(self) -> None:
        if not hasattr(self, "route_combo"):
            return
        text = self.route_combo.currentText().strip()
        names = sorted(self.routes.keys())
        self.route_combo.blockSignals(True)
        self.route_combo.clear()
        self.route_combo.addItems(names)
        if text and text in names:
            self.route_combo.setCurrentText(text)
        elif names:
            self.route_combo.setCurrentIndex(0)
        else:
            self.route_combo.setCurrentText("")
        self.route_combo.blockSignals(False)
        if hasattr(self, "lbl_route_info"):
            if self.map_path is None:
                self.lbl_route_info.setText("Load a map to manage persistent routes.")
            elif names:
                self.lbl_route_info.setText(
                    f"Saved routes for this map: {', '.join(names)}  "
                    f"({routes_path_for(self.map_path).name})"
                )
            else:
                self.lbl_route_info.setText(
                    f"No saved routes yet for this map. File: "
                    f"{routes_path_for(self.map_path).name}"
                )

    def _save_routes_now(self) -> None:
        if self.map_path is None:
            return
        save_routes(self.map_path, {
            "active": self.waypoints,
            "routes": self.routes,
        })

    def _snap_to_free(self, wx: float, wy: float) -> Optional[tuple[float, float, bool]]:
        """Snap a world point to the nearest free pixel if needed.

        Returns (x, y, snapped) or None when no free cell is nearby.
        """
        if self.map is None or not getattr(self.map, "calibrated", False):
            return None
        m = self.map
        try:
            px, py = m.world_to_pixel(wx, wy)
        except Exception:
            return None
        c0, r0 = int(round(px)), int(round(py))
        if 0 <= c0 < m.w and 0 <= r0 < m.h and bool(m.free[r0, c0]):
            return wx, wy, False
        best = None
        best_d = 1e18
        rad = 10
        for rr in range(max(0, r0 - rad), min(m.h, r0 + rad + 1)):
            for cc in range(max(0, c0 - rad), min(m.w, c0 + rad + 1)):
                if not m.free[rr, cc]:
                    continue
                d = (cc - px) ** 2 + (rr - py) ** 2
                if d < best_d:
                    best_d = d
                    best = (cc, rr)
        if best is None:
            return None
        nx, ny = m.pixel_to_world(best[0], best[1])
        return nx, ny, True

    def _add_waypoint_at(self, wx: float, wy: float, name: Optional[str] = None) -> None:
        if self.map is None or not getattr(self.map, "calibrated", False):
            self._set_status("Load and calibrate a map before adding waypoints.", "warn")
            return
        snapped = self._snap_to_free(wx, wy)
        if snapped is None:
            self._set_status(
                f"No free map space near ({wx:.2f}, {wy:.2f}) m - waypoint not added.",
                "warn",
            )
            return
        nx, ny, was_snapped = snapped
        used = {p["name"] for p in self.waypoints}
        n = len(self.waypoints) + 1
        while f"WP{n}" in used:
            n += 1
        wp = {"name": (name or f"WP{n}"), "x": float(nx), "y": float(ny)}
        self.waypoints.append(wp)
        self._save_routes_now()
        self._refresh_waypoint_ui()
        self._set_status(
            f"Added waypoint {wp['name']} at ({nx:.2f}, {ny:.2f}) m"
            + (" (snapped to nearest free cell)" if was_snapped else "")
            + ". Click 'Plan preview' or 'Start navigation'.",
            "ok",
        )

    def _on_add_wp_toggled(self, checked: bool) -> None:
        if checked:
            if self._active:
                self._set_status(
                    "Stop navigation / exploration before editing waypoints.", "warn"
                )
                self._add_waypoint_mode = False
                self._rebuild_mode_flags()
                return
            if self.map is None or not getattr(self.map, "calibrated", False):
                self._set_status(
                    "Load and calibrate a map before adding waypoints.", "warn"
                )
                self._add_waypoint_mode = False
                self._rebuild_mode_flags()
                return
            self._pick_reloc_mode = False
            self._add_waypoint_mode = True
            self._set_status(
                "Add waypoint mode: left-click the calibrated map to add waypoints.",
                "info",
            )
        else:
            self._add_waypoint_mode = False
            self._set_status("Add waypoint mode off.", "muted")
        self._rebuild_mode_flags()

    def _rename_waypoint_dialog(self, item) -> None:
        try:
            row = self.wp_list.row(item)
        except Exception:
            row = -1
        if row < 0 or row >= len(self.waypoints):
            return
        old = self.waypoints[row].get("name", f"WP{row + 1}")
        text, ok = QtWidgets.QInputDialog.getText(
            self, "Rename waypoint", f"Name for waypoint {row + 1}:", text=old
        )
        if not ok:
            return
        new = text.strip()
        if not new:
            return
        self.waypoints[row]["name"] = new
        self._save_routes_now()
        self._refresh_waypoint_ui()
        self._set_status(f"Renamed waypoint to '{new}'.", "ok")

    def _undo_waypoint(self) -> None:
        if self._active:
            self._set_status("Stop the active task before editing waypoints.", "warn")
            return
        if not self.waypoints:
            self._set_status("No waypoints to undo.", "muted")
            return
        removed = self.waypoints.pop()
        self._save_routes_now()
        self._refresh_waypoint_ui()
        self._set_status(f"Removed last waypoint {removed.get('name', '')}.", "muted")

    def _remove_selected_waypoint(self) -> None:
        if self._active:
            self._set_status("Stop the active task before editing waypoints.", "warn")
            return
        row = self.wp_list.currentRow() if hasattr(self, "wp_list") else -1
        if row < 0 or row >= len(self.waypoints):
            self._set_status("Select a waypoint in the list first.", "warn")
            return
        removed = self.waypoints.pop(row)
        self._save_routes_now()
        self._refresh_waypoint_ui()
        self._set_status(f"Removed waypoint {removed.get('name', '')}.", "muted")

    def _clear_waypoints(self) -> None:
        if self._active:
            self._set_status("Stop the active task before editing waypoints.", "warn")
            return
        if not self.waypoints:
            self._set_status("No waypoints to clear.", "muted")
            return
        ans = QtWidgets.QMessageBox.question(
            self, "Clear waypoints",
            f"Remove all {len(self.waypoints)} active waypoints from this map?\n"
            "Saved routes are kept.",
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.No,
            QtWidgets.QMessageBox.StandardButton.No,
        )
        if ans != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.waypoints = []
        self.preview_path = []
        self._save_routes_now()
        self._refresh_waypoint_ui()
        self._dirty = True
        self._set_status("Cleared active waypoints (saved routes kept).", "muted")

    def _save_route(self) -> None:
        if self.map_path is None:
            self._set_status("Load a map before saving routes.", "warn")
            return
        name = self.route_combo.currentText().strip()
        if not name:
            self._set_status("Type a route name first.", "warn")
            return
        if not self.waypoints:
            self._set_status("Add at least one waypoint before saving a route.", "warn")
            return
        self.routes[name] = [dict(p) for p in self.waypoints]
        self._save_routes_now()
        self._refresh_route_ui()
        self.route_combo.setCurrentText(name)
        self._set_status(
            f"Saved route '{name}' ({len(self.waypoints)} waypoints) for this map.",
            "ok",
        )

    def _load_route(self) -> None:
        if self._active:
            self._set_status("Stop the active task before loading a route.", "warn")
            return
        if self.map_path is None:
            self._set_status("Load a map first.", "warn")
            return
        name = self.route_combo.currentText().strip()
        if name not in self.routes:
            self._set_status(f"No saved route named '{name}'.", "warn")
            return
        self.waypoints = [dict(p) for p in self.routes[name]]
        self._save_routes_now()
        self._refresh_waypoint_ui()
        self._set_status(
            f"Loaded route '{name}' ({len(self.waypoints)} waypoints) as active route.",
            "ok",
        )

    def _delete_route(self) -> None:
        name = self.route_combo.currentText().strip()
        if name not in self.routes:
            self._set_status(f"No saved route named '{name}'.", "warn")
            return
        ans = QtWidgets.QMessageBox.question(
            self, "Delete route", f"Delete saved route '{name}'?",
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.No,
            QtWidgets.QMessageBox.StandardButton.No,
        )
        if ans != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self.routes.pop(name, None)
        self._save_routes_now()
        self._refresh_route_ui()
        self._set_status(f"Deleted saved route '{name}'.", "muted")

    # ------------------------------------------------------------------ #
    # Relocalization
    # ------------------------------------------------------------------ #
    def _rebuild_mode_flags(self) -> None:
        if hasattr(self, "btn_add_wp"):
            self.btn_add_wp.blockSignals(True)
            self.btn_add_wp.setChecked(bool(self._add_waypoint_mode))
            self.btn_add_wp.blockSignals(False)
        if hasattr(self, "btn_pick_reloc"):
            self.btn_pick_reloc.blockSignals(True)
            self.btn_pick_reloc.setChecked(bool(self._pick_reloc_mode))
            self.btn_pick_reloc.blockSignals(False)

    def _on_pick_reloc_toggled(self, checked: bool) -> None:
        if checked:
            if self._active:
                self._set_status(
                    "Stop navigation / exploration before relocalizing.", "warn"
                )
                self._pick_reloc_mode = False
                self._rebuild_mode_flags()
                return
            if self.map is None or not getattr(self.map, "calibrated", False):
                self._set_status(
                    "Load and calibrate a map before picking a relocalization pose.",
                    "warn",
                )
                self._pick_reloc_mode = False
                self._rebuild_mode_flags()
                return
            self._add_waypoint_mode = False
            self._pick_reloc_mode = True
            self._reloc_status(
                "Pick on map: left-click the map to fill x/y. Heading still comes "
                "from the heading field.",
                "info",
            )
        else:
            self._pick_reloc_mode = False
        self._rebuild_mode_flags()

    def _reloc_from_pose(self) -> None:
        pose = self._get_pose()
        if pose is None:
            self._reloc_status("No fresh robot pose available.", "warn")
            return
        x, y, th = pose
        self.spin_rx.setValue(float(x))
        self.spin_ry.setValue(float(y))
        self.spin_rtheta.setValue(float(math.degrees(wrap_angle(th))))
        self._reloc_status(
            "Copied current robot pose into the fields. Edit if needed.", "muted"
        )

    def relocalize_absolute(self) -> None:
        self._do_relocalize("absolute")

    def relocalize_pose(self) -> None:
        self._do_relocalize("pose")

    def _do_relocalize(self, kind: str) -> None:
        if self._active:
            self._set_status("Stop navigation / exploration before relocalizing.", "warn")
            return
        if not self._http_connected():
            self._reloc_status("HTTP robot connection required for relocalization.", "danger")
            return
        if self.robot_mode in (2, 3):
            self._reloc_status(
                "Refusing relocalization in mapping mode - return to navigation mode "
                "(SAVE MAP) first.",
                "warn",
            )
            return
        now = time.time()
        if self._http_speed is not None and now - self._http_speed[1] <= 2.5:
            sp = self._http_speed[0]
            try:
                vx = abs(float(sp.get("vx", 0.0)))
                vth = abs(float(sp.get("vth", 0.0)))
            except (TypeError, ValueError):
                vx, vth = 0.0, 0.0
            if vx > 0.05 or vth > 0.5:
                self._reloc_status(
                    f"Robot appears to be moving (vx={vx:.2f}, vth={vth:.1f}) - "
                    "wait until it is stationary.",
                    "warn",
                )
                return
        x = float(self.spin_rx.value())
        y = float(self.spin_ry.value())
        theta = math.radians(float(self.spin_rtheta.value()))
        theta_deg = float(self.spin_rtheta.value())
        label = "relocalize absolute" if kind == "absolute" else "relocalize pose"
        if kind == "absolute":
            desc = (
                "FORCE the robot's pose to this value immediately.\n"
                "Use only when localization is badly wrong and you are certain of the "
                "robot's exact position and heading."
            )
        else:
            desc = (
                "RESET the robot's localization to this starting pose and let onboard "
                "SLAM re-localize from the laser scan."
            )
        ans = QtWidgets.QMessageBox.question(
            self,
            "Confirm relocalization",
            f"Relocalization target:\n"
            f"  x = {x:.3f} m\n  y = {y:.3f} m\n  heading = {theta_deg:.1f}° "
            f"({theta:.3f} rad)\n\n{desc}\n\n"
            "The robot must be stationary. Wrong relocalization can cause unsafe "
            "navigation later. Continue?",
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.No,
            QtWidgets.QMessageBox.StandardButton.No,
        )
        if ans != QtWidgets.QMessageBox.StandardButton.Yes:
            return
        host = self.host

        def fn():
            cli = RobotClient(host)
            try:
                if kind == "absolute":
                    return cli.reloc_absolute(x, y, theta)
                return cli.reloc_pose(x, y, theta)
            finally:
                cli.close()

        def ok(res) -> None:
            self._jump_times = []
            self._last_jump_pose = None
            self._last_traj_pose = None
            self.trajectory = []
            msg = (
                f"Relocalization accepted ({kind}) to "
                f"({x:.2f}, {y:.2f}, {theta_deg:.1f}°). "
                "Waiting for the new pose and checking scan alignment."
            )
            self._reloc_status(msg, "ok")
            self._set_status(msg, "ok")
            self._log(f"{label}({x:.3f}, {y:.3f}, {theta:.3f}) -> {res}")
            self._health_sig = None
            self._dirty = True

        self._reloc_status(f"Sending {label} ...", "info")
        self._thread_call(label, fn, ok)

    # ------------------------------------------------------------------ #
    # Task start / stop (waypoint navigation + frontier exploration)
    # ------------------------------------------------------------------ #
    def _confirm(self, title: str, text: str) -> bool:
        ans = QtWidgets.QMessageBox.question(
            self, title, text,
            QtWidgets.QMessageBox.StandardButton.Yes
            | QtWidgets.QMessageBox.StandardButton.No,
            QtWidgets.QMessageBox.StandardButton.No,
        )
        return ans == QtWidgets.QMessageBox.StandardButton.Yes

    def _sync_nav_params(self) -> None:
        if hasattr(self, "spin_radius"):
            self.robot_radius = float(clamp(self.spin_radius.value(), 0.05, 1.0))
        self.nav.robot_radius = self.robot_radius
        if hasattr(self, "spin_lookahead"):
            self.nav.lookahead = float(clamp(self.spin_lookahead.value(), 0.15, 1.0))
        if hasattr(self, "spin_heading_tol"):
            self.nav.heading_tolerance_deg = float(
                clamp(self.spin_heading_tol.value(), 5.0, 60.0)
            )
        self.nav.invert_turn = self.invert_turn
        self.nav.lidar_enabled = self.lidar_enabled
        self.nav.obstacle_distance = self.obstacle_distance

    def _map_matches_robot(self) -> tuple[bool, str]:
        """Check loaded map vs robot current map. Returns (ok, message)."""
        name, alias, _ = self._current_map_info
        if self.map is None:
            return False, "Load a map first."
        if not getattr(self.map, "calibrated", False):
            return False, "The loaded map is not calibrated. Maps tab → Auto-calibrate."
        if not (name or alias):
            return False, (
                "Robot current map is unknown. Connect HTTP so the app can verify "
                "the loaded map is the robot's current map."
            )
        if self.map_path is None or not self.map_store.match_current(
                self.map_path.stem, name, alias):
            return False, (
                "The loaded local map is NOT the robot's current map "
                f"({alias or name}). Download/load the robot's current map first."
            )
        return True, ""

    def _preflight_autonomous(self, need_mapping: bool) -> Optional[str]:
        """Common safety checks before autonomous motion. Returns error or None."""
        if self._active:
            return "A task is already active - press STOP first."
        if not self.serial.connected:
            return "Serial not connected - motion disabled. Connect serial first."
        if not self._http_connected():
            return (
                "HTTP robot connection required (pose/laser/current map + "
                "localization health). Connect HTTP first."
            )
        if self.robot_mode is None:
            return "Robot mode unknown - wait for the serial model:request reply."
        if need_mapping:
            if self.robot_mode != 2:
                return (
                    "Exploration needs MAPPING mode (model:2). "
                    "Drive / Map tab → START MAPPING first."
                )
        else:
            if self.robot_mode != 1:
                return (
                    "Navigation needs NAVIGATION mode (model:1). "
                    f"Robot is currently in {MODES.get(self.robot_mode, self.robot_mode)!r}."
                )
        ok, msg = self._map_matches_robot()
        if not ok:
            return msg
        pose = self._get_pose()
        if pose is None:
            return "No fresh robot pose available."
        if self._estop_pressed():
            return "EMERGENCY STOP reports pressed (emergencyButton=0) - motion blocked."
        if self._http_battery is not None:
            try:
                bat = int(self._http_battery[0].get("battery"))
                if bat <= 15:
                    return f"Battery too low ({bat}%) for autonomous motion - charge first."
            except (TypeError, ValueError):
                pass
        if not self.lidar_enabled:
            return (
                "LiDAR obstacle stopping is DISABLED. Enable it on the Drive / Map tab "
                "before autonomous motion."
            )
        now = time.time()
        if self.lidar_distance is None or now - self.lidar_last_time > self.lidar_stale_s:
            return (
                "No fresh front-lidar distance from serial. Wait for laser[d] frames "
                "before autonomous motion."
            )
        return None

    def _on_nav_path(self, path) -> None:
        self.preview_path = [
            (float(p[0]), float(p[1])) for p in (path or [])
            if p is not None and len(p) >= 2
        ]
        self._dirty = True

    def _unmapped_scan_points(self, map_, pose=None,
                              max_range: float = 3.5
                              ) -> list[tuple[float, float]]:
        """Fresh LiDAR points that are obstacles inside mapped free space."""
        if self._http_laser is None:
            return []
        pts, ts = self._http_laser
        if pts is None or len(pts) == 0:
            return []
        if time.time() - float(ts) > 3.0:
            return []
        try:
            near = (pose[0], pose[1]) if pose is not None else None
            return map_.unmapped_scan_points(
                pts, near_xy=near, max_range=max_range
            )
        except Exception:
            return []

    def _plan_leg_with_live_obstacles(self, map_, pose, start_xy, goal_xy
                                      ) -> Optional[list[tuple[float, float]]]:
        """A* leg that bends around both mapped walls and live LiDAR points."""
        scan_pts = self._unmapped_scan_points(map_, pose)
        r_full = max(0.30, float(self.robot_radius) + 0.20)
        r_small = max(float(self.robot_radius) + 0.06,
                      min(0.18, r_full * 0.6))
        radii = [r_full]
        if r_small < r_full - 1e-6:
            radii.append(r_small)
        if scan_pts:
            for radius in radii:
                try:
                    mask = map_.extra_obstacle_mask(scan_pts, radius)
                    leg = map_.plan(start_xy, goal_xy, self.robot_radius, mask)
                except Exception:
                    leg = None
                if leg is not None:
                    return leg
        return map_.plan(start_xy, goal_xy, self.robot_radius)

    def plan_route_preview(self) -> None:
        if self._active:
            self._set_task_status(
                "Stop the active task before planning a preview.", "warn"
            )
            return
        if self.map is None or not getattr(self.map, "calibrated", False):
            self._set_task_status(
                "Load and calibrate a map before planning.", "warn"
            )
            return
        pose = self._get_pose()
        if pose is None:
            self._set_task_status("No fresh robot pose available.", "warn")
            return
        if not self.waypoints:
            self._set_task_status("Add at least one waypoint first.", "warn")
            return
        self._sync_nav_params()
        radius = self.robot_radius
        path: list[tuple[float, float]] = []
        cur = (float(pose[0]), float(pose[1]))
        try:
            for i, wp in enumerate(self.waypoints):
                goal = (float(wp["x"]), float(wp["y"]))
                leg = self._plan_leg_with_live_obstacles(
                    self.map, pose, cur, goal
                )
                if leg is None:
                    self._on_nav_path(path)
                    self._set_task_status(
                        f"No A* path from "
                        f"{'robot' if i == 0 else 'waypoint ' + str(i)} to "
                        f"waypoint {i + 1} ({wp.get('name', '')}) at "
                        f"({goal[0]:.2f}, {goal[1]:.2f}) with radius {radius:.2f} m.",
                        "danger",
                    )
                    return
                if path:
                    path.extend(leg[1:])
                else:
                    path.extend(leg)
                cur = goal
        except Exception as exc:
            self._set_task_status(
                f"Planning error: {type(exc).__name__}: {exc}", "danger"
            )
            return
        self._on_nav_path(path)
        if len(path) < 2:
            self._set_task_status(
                "Route is already at the robot / waypoint - empty path.", "warn"
            )
            return
        self._set_task_status(
            f"Preview: {path_length(path):.2f} m A* path through "
            f"{len(self.waypoints)} waypoint(s), robot radius {radius:.2f} m, "
            f"{len(path)} path vertices. Press 'Start navigation' to execute.",
            "ok",
        )
        self._log(
            f"Planned preview: {path_length(path):.2f} m, {len(path)} vertices"
        )

    def start_navigation(self) -> None:
        err = self._preflight_autonomous(need_mapping=False)
        if err:
            self._set_task_status(err, "warn" if "already" in err else "danger")
            return
        if not self.waypoints:
            self._set_task_status("Add at least one waypoint first.", "warn")
            return
        self._sync_nav_params()
        radius = self.robot_radius
        pose = self._get_pose()
        assert pose is not None
        # Pre-check the full route before asking for confirmation.
        path: list[tuple[float, float]] = []
        cur = (float(pose[0]), float(pose[1]))
        for i, wp in enumerate(self.waypoints):
            goal = (float(wp["x"]), float(wp["y"]))
            leg = self._plan_leg_with_live_obstacles(
                self.map, pose, cur, goal
            )
            if leg is None:
                self._set_task_status(
                    f"No A* path to waypoint {i + 1} ({wp.get('name', '')}) with "
                    f"radius {radius:.2f} m - navigation not started.",
                    "danger",
                )
                return
            if path:
                path.extend(leg[1:])
            else:
                path.extend(leg)
            cur = goal
        total = path_length(path)
        pose_txt = f"x={pose[0]:.2f}, y={pose[1]:.2f}, heading={math.degrees(pose[2]):.0f}°"
        if not self._confirm(
            "Start waypoint navigation",
            f"Robot will move AUTONOMOUSLY over serial.\n\n"
            f"Robot pose: {pose_txt}\n"
            f"Waypoints: {len(self.waypoints)} → "
            + ", ".join(str(w.get('name', '')) for w in self.waypoints[:8])
            + (" ..." if len(self.waypoints) > 8 else "")
            + f"\nPlanned path: {total:.2f} m (A*, radius {radius:.2f} m)\n"
            f"Mode: navigation · LiDAR stop < {self.obstacle_distance:.2f} m · "
            f"speed {self.speed}% · heading tol ±{self.nav.heading_tolerance_deg:.0f}°\n\n"
            "Make sure the area is clear, the robot is on the current map, and you "
            "can reach the STOP button. Continue?",
        ):
            self._set_task_status("Navigation cancelled by operator.", "muted")
            return
        ok, msg = self.nav.start_navigation(self.waypoints)
        if not ok:
            self._set_task_status(msg or "Could not start navigation.", "danger")
            return
        self._set_task_status(
            f"Navigation started: {len(self.waypoints)} waypoint(s), "
            f"{total:.2f} m planned. Press STOP or Space to cancel.",
            "info",
        )
        self._log(
            f"START navigation: {len(self.waypoints)} waypoints, {total:.2f} m"
        )
        self._update_task_buttons()

    def start_exploration(self) -> None:
        err = self._preflight_autonomous(need_mapping=True)
        if err:
            self._set_task_status(err, "warn" if "already" in err else "danger")
            return
        self._sync_nav_params()
        min_cells = int(self.spin_min_cells.value())
        refresh_s = float(self.spin_map_refresh.value())
        minutes = float(self.spin_explore_minutes.value())
        max_goals = int(self.spin_max_goals.value())
        try:
            cov = self.map.coverage()
            cov_txt = (
                f"free {cov['free_pct']:.1f}% / unknown {cov['unknown_pct']:.1f}%"
            )
        except Exception:
            cov_txt = "--"
        if not self._confirm(
            "Start autonomous exploration",
            "Robot will move AUTONOMOUSLY in MAPPING mode and explore frontiers "
            "on its onboard SLAM map.\n\n"
            f"Map coverage now: {cov_txt}\n"
            f"Min frontier cluster: {min_cells} cells\n"
            f"Time limit: {minutes:.1f} min    Max goals: "
            f"{max_goals if max_goals else 'unlimited'}\n"
            f"Live map refresh every {refresh_s:.1f} s\n"
            f"LiDAR stop < {self.obstacle_distance:.2f} m · speed {self.speed}%\n"
            f"Auto SAVE MAP on finish: "
            f"{'yes' if self.chk_auto_save.isChecked() else 'no'}\n\n"
            "Make sure the area is clear, doors/cables are safe, and you can reach "
            "the STOP button. Continue?",
        ):
            self._set_task_status("Exploration cancelled by operator.", "muted")
            return
        ok, msg = self.nav.start_exploration(
            min_cells=min_cells, minutes=minutes, max_goals=max_goals
        )
        if not ok:
            self._set_task_status(msg or "Could not start exploration.", "danger")
            self._update_task_buttons()
            return
        self._set_task_status(
            f"Exploration started: min {min_cells} cells, time limit "
            f"{minutes:.1f} min, live map refresh {refresh_s:.1f} s. "
            "Press STOP or Space to cancel.",
            "info",
        )
        self._log(
            f"START exploration: min_cells={min_cells}, minutes={minutes}, "
            f"max_goals={max_goals}, refresh={refresh_s}s"
        )
        self._map_refresh_next = time.time() + 0.5
        self._update_task_buttons()

    def _on_task_state_change(self, active: bool, mode: Optional[str],
                              reason: str) -> None:
        self._active = bool(active)
        self._task_mode = mode if active else None
        if active:
            self.pressed.clear()
            if mode == "explore":
                self._map_refresh_next = time.time() + 0.5
            self._log(f"Task started: {mode}")
            self._update_task_buttons()
            self._dirty = True
            return
        self.pressed.clear()
        self._map_refresh_next = 0.0
        self._log(f"Task ended: mode={mode}, reason={reason}")
        self._update_task_buttons()
        self._dirty = True
        self._health_sig = None
        if (mode == "explore" and reason == "finished"
                and hasattr(self, "chk_auto_save")
                and self.chk_auto_save.isChecked()
                and self.nav.explore_goal_count > 0):
            self._log("Exploration finished - auto SAVE MAP requested.")
            self._set_mapping_status(
                "Exploration finished. Auto-saving map on robot...", "info"
            )
            QtCore.QTimer.singleShot(400, lambda: self.save_map())

    def _update_task_buttons(self) -> None:
        if not hasattr(self, "btn_start_nav"):
            return
        serial_ok = self.serial.connected
        has_map = bool(
            self.map is not None and getattr(self.map, "calibrated", False)
        )
        busy = bool(self._active)
        self.btn_start_nav.setEnabled(serial_ok and has_map and not busy)
        self.btn_plan_route.setEnabled(has_map and not busy)
        self.btn_start_explore.setEnabled(serial_ok and has_map and not busy)
        self.btn_stop_nav.setEnabled(busy)
        self.btn_stop_explore.setEnabled(busy)
        self.btn_start_mapping.setEnabled(serial_ok and not busy)
        self.btn_save_map.setEnabled(serial_ok)
        self.btn_stop_save_explore.setEnabled(serial_ok)
        for name in ("btn_add_wp",):
            if hasattr(self, name):
                getattr(self, name).setEnabled(not busy)

    # ------------------------------------------------------------------ #
    # Periodic control / UI ticks
    # ------------------------------------------------------------------ #
    def _control_tick(self) -> None:
        if self._closed:
            return
        now = time.time()
        # Serial heartbeat (same as reeman_remote.py)
        if self.serial.connected and now - self._last_heartbeat >= 5.0:
            self.serial.send("keep_connect")
            self._last_heartbeat = now

        if self.nav.active:
            if not self.serial.connected:
                self.nav.stop("Serial disconnected - task stopped.", "danger")
                return
            if self.nav.mode == "nav" and self.robot_mode is not None \
                    and self.robot_mode != 1:
                self.nav.stop(
                    "Robot left navigation mode "
                    f"({MODES.get(self.robot_mode, self.robot_mode)}) - stopped.",
                    "danger",
                )
                return
            if self.nav.mode == "explore" and self.robot_mode == 1:
                self.nav.stop(
                    "Robot left mapping mode - exploration stopped.", "warn"
                )
                return
            self.nav.tick(now)
            if self.nav.active and self.nav.mode == "explore" \
                    and now >= self._map_refresh_next:
                interval = (
                    float(self.spin_map_refresh.value())
                    if hasattr(self, "spin_map_refresh")
                    else DEFAULT_MAP_REFRESH_S
                )
                if not self._map_fetch_busy and not self._auto_calib_busy:
                    self._map_refresh_next = now + max(1.0, interval)
                    self._refresh_current_map_async(
                        select_after=False, quiet=True
                    )
            return

        if self.pressed:
            if self._estop_pressed():
                self.pressed.clear()
                self._obstacle_blocked = False
                self._robot_stop()
                self._set_status(
                    "EMERGENCY STOP reports pressed - motion blocked.", "danger"
                )
                return
            if self.serial.connected and now - self._last_motion_send >= SEND_PERIOD:
                self._manual_apply()

    def _ui_tick(self) -> None:
        if self._closed:
            return
        now = time.time()
        self._update_connection_labels()
        self._update_health()
        if (self._saving_map
                and now - self._mapping_save_started > 30.0):
            self._saving_map = False
            msg = (
                "save_map timed out waiting for the robot to return to navigation "
                "mode. Check the robot / serial link."
            )
            self._set_mapping_status(msg, "danger")
            self._set_status(msg, "danger")
            self._log(msg)
            if self.serial.connected:
                self.serial.send("model:request")
        self._update_task_buttons()

    # ------------------------------------------------------------------ #
    # Plot overlays
    # ------------------------------------------------------------------ #
    def _clear_wp_labels(self) -> None:
        for item in getattr(self, "_wp_label_items", []):
            try:
                self.plot.removeItem(item)
            except Exception:
                pass
        self._wp_label_items = []

    def _redraw_overlays(self) -> None:
        if not hasattr(self, "map_img"):
            return
        m = self.map
        calibrated = bool(
            m is not None
            and getattr(m, "calibrated", False)
            and self._view_world
        )
        if m is None:
            self.laser_item.clear()
            self.frontier_item.clear()
            self.waypoint_item.clear()
            self.goal_item.clear()
            self.robot_item.clear()
            self.traj_item.setData([], [])
            self.path_item.setData([], [])
            self.heading_item.setData([], [])
            self.uncal_text.setVisible(False)
            self._clear_wp_labels()
            self._wp_text_sig = None
            self._update_coverage_label()
            return

        if not calibrated:
            self.laser_item.clear()
            self.frontier_item.clear()
            self.waypoint_item.clear()
            self.goal_item.clear()
            self.robot_item.clear()
            self.traj_item.setData([], [])
            self.path_item.setData([], [])
            self.heading_item.setData([], [])
            self._clear_wp_labels()
            self._wp_text_sig = None
            self.uncal_text.setText(
                "Map is not calibrated\n"
                "Maps tab → Auto-calibrate (live) or enter calibration"
            )
            if self._view_world:
                try:
                    wx, wy = m.pixel_to_world(m.w / 2.0, m.h / 2.0)
                except Exception:
                    wx, wy = 0.0, 0.0
                self.uncal_text.setPos(wx, wy)
            else:
                self.uncal_text.setPos(m.w / 2.0, m.h / 2.0)
            self.uncal_text.setVisible(True)
            self._update_coverage_label()
            return

        self.uncal_text.setVisible(False)
        now = time.time()

        # live world-frame lidar
        if (self._http_laser is not None
                and now - self._http_laser[1] <= 3.0
                and len(self._http_laser[0]) > 0):
            pts = self._http_laser[0]
            self.laser_item.setData(x=pts[:, 0], y=pts[:, 1])
        else:
            self.laser_item.clear()

        # observed robot trajectory
        if self.trajectory:
            arr = np.asarray(self.trajectory, dtype=np.float64)
            self.traj_item.setData(arr[:, 0], arr[:, 1])
        else:
            self.traj_item.setData([], [])

        # current A* path (preview or active leg)
        if self.preview_path:
            arr = np.asarray(self.preview_path, dtype=np.float64)
            self.path_item.setData(arr[:, 0], arr[:, 1])
        else:
            self.path_item.setData([], [])

        # robot dot + heading
        pose = self._get_pose()
        if pose is not None:
            x, y, th = pose
            self.robot_item.setData([x], [y])
            self.heading_item.setData(
                [x, x + 0.35 * math.cos(th)],
                [y, y + 0.35 * math.sin(th)],
            )
        else:
            self.robot_item.clear()
            self.heading_item.setData([], [])

        # waypoints + labels
        if self.waypoints:
            self.waypoint_item.setData(
                [float(p["x"]) for p in self.waypoints],
                [float(p["y"]) for p in self.waypoints],
            )
        else:
            self.waypoint_item.clear()
        sig = tuple(
            (p["name"], round(float(p["x"]), 3), round(float(p["y"]), 3))
            for p in self.waypoints
        )
        if sig != getattr(self, "_wp_text_sig", None):
            self._clear_wp_labels()
            for p in self.waypoints:
                try:
                    txt = pg.TextItem(
                        str(p["name"]), color="#fde047", anchor=(0.5, 1.15)
                    )
                    txt.setPos(float(p["x"]), float(p["y"]))
                    self.plot.addItem(txt)
                    self._wp_label_items.append(txt)
                except Exception:
                    pass
            self._wp_text_sig = sig

        # current navigation / exploration goal
        goal = None
        if self.nav.active:
            if self.nav.mode == "explore" and self.nav.goal is not None:
                goal = self.nav.goal
            elif (self.nav.mode == "nav"
                  and self.nav.goal_idx < len(self.nav.nodes)):
                goal = self.nav.nodes[self.nav.goal_idx]
        if goal is not None:
            self.goal_item.setData([float(goal[0])], [float(goal[1])])
        else:
            self.goal_item.clear()

        # frontiers (clusters cached per map revision / min-cell setting)
        if self._frontier_show:
            min_cells = (
                int(self.spin_min_cells.value())
                if hasattr(self, "spin_min_cells")
                else DEFAULT_MIN_FRONTIER_CELLS
            )
            if (self._frontier_rev != self._map_rev
                    or self._frontier_min_cells_used != min_cells):
                try:
                    clusters = m.frontier_clusters(
                        radius_m=self.robot_radius,
                        min_cells=max(2, min_cells),
                        max_clusters=120,
                    )
                except Exception:
                    clusters = []
                pts: list[tuple[float, float]] = []
                for g in clusters:
                    try:
                        cxp, cyp = g.get("centroid", (g["px"], g["py"]))
                        wx, wy = m.pixel_to_world(float(cxp), float(cyp))
                        pts.append((wx, wy))
                    except Exception:
                        continue
                self._frontier_cache = pts
                self._frontier_rev = self._map_rev
                self._frontier_min_cells_used = min_cells
            if self._frontier_cache:
                arr = np.asarray(self._frontier_cache, dtype=np.float64)
                self.frontier_item.setData(x=arr[:, 0], y=arr[:, 1])
            else:
                self.frontier_item.clear()
        else:
            self.frontier_item.clear()

        self._update_coverage_label()

    # ------------------------------------------------------------------ #
    # Keyboard / focus / close handling
    # ------------------------------------------------------------------ #
    KEY_TO_MOTION = {
        QtCore.Qt.Key.Key_Up: "Up",
        QtCore.Qt.Key.Key_Down: "Down",
        QtCore.Qt.Key.Key_Left: "Left",
        QtCore.Qt.Key.Key_Right: "Right",
    }

    def _typing_in_widget(self) -> bool:
        """True when keyboard input belongs to a real text field.

        Spin boxes are excluded on purpose: on the Drive / Map tab the only
        spin box is the obstacle distance control, and arrow keys must keep
        driving the robot even if that control still has focus.
        """
        fw = QtWidgets.QApplication.focusWidget()
        if fw is None:
            return False
        if isinstance(fw, (QtWidgets.QPlainTextEdit, QtWidgets.QTextEdit)):
            return True
        if isinstance(fw, QtWidgets.QComboBox):
            return bool(fw.isEditable())
        if isinstance(fw, QtWidgets.QLineEdit):
            parent = fw.parent()
            while parent is not None:
                if isinstance(parent, QtWidgets.QAbstractSpinBox):
                    return False
                parent = parent.parent()
            return True
        return False

    def _drive_tab_active(self) -> bool:
        return (hasattr(self, "tabs")
                and self.tabs.currentIndex() == self._drive_tab_index)

    def _handle_key_press(self, event) -> bool:
        key = event.key()
        repeat = event.isAutoRepeat()
        if key in (QtCore.Qt.Key.Key_Space, QtCore.Qt.Key.Key_Escape):
            if repeat or self._typing_in_widget():
                return False
            self.emergency_stop()
            event.accept()
            return True
        if key in self.KEY_TO_MOTION:
            if not self._drive_tab_active() or self._typing_in_widget():
                return False
            name = self.KEY_TO_MOTION[key]
            if not repeat and name not in self.pressed:
                self._tele_button_press(name)
            event.accept()
            return True
        if key == QtCore.Qt.Key.Key_T:
            if repeat or self._typing_in_widget():
                return False
            if hasattr(self, "chk_invert_turn"):
                self.chk_invert_turn.setChecked(not self.invert_turn)
            event.accept()
            return True
        return False

    def _handle_key_release(self, event) -> bool:
        if event.key() in self.KEY_TO_MOTION:
            if event.isAutoRepeat():
                event.accept()
                return True
            name = self.KEY_TO_MOTION[event.key()]
            if name in self.pressed:
                self.pressed.discard(name)
                if not self._active:
                    self._manual_apply()
            event.accept()
            return True
        return False

    def eventFilter(self, obj, event) -> bool:
        """Route keys pressed in any child widget to the teleop handlers.

        Without this, Qt gives arrow keys to whichever Drive / Map control has
        focus (slider changes speed, scroll area scrolls, buttons move focus)
        and they never reach the robot teleop handlers.
        """
        try:
            et = event.type()
            if et in (QtCore.QEvent.Type.KeyPress, QtCore.QEvent.Type.KeyRelease):
                if isinstance(obj, QtWidgets.QWidget) and obj.window() is self:
                    if et == QtCore.QEvent.Type.KeyPress:
                        if self._handle_key_press(event):
                            return True
                    else:
                        if self._handle_key_release(event):
                            return True
        except Exception:
            pass
        return super().eventFilter(obj, event)

    def keyPressEvent(self, event) -> None:
        if self._handle_key_press(event):
            return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event) -> None:
        if self._handle_key_release(event):
            return
        super().keyReleaseEvent(event)

    def changeEvent(self, event) -> None:
        try:
            if (event.type() == QtCore.QEvent.Type.ActivationChange
                    and not self.isActiveWindow()
                    and self.pressed):
                self.pressed.clear()
                if not self._active:
                    self._manual_apply()
        except Exception:
            pass
        super().changeEvent(event)

    def emergency_stop(self) -> None:
        was_active = self.nav.active
        if was_active:
            try:
                self.nav.stop("EMERGENCY STOP pressed by operator.", "danger")
            except Exception:
                pass
        self.pressed.clear()
        self._obstacle_blocked = False
        self._robot_stop()
        self._set_status(
            "EMERGENCY STOP: task cancelled and move[0,0] sent."
            if was_active else "STOP: move[0,0] sent.",
            "danger",
        )
        self._log("STOP pressed (move[0,0])")
        self._update_task_buttons()

    def closeEvent(self, event) -> None:
        self._closed = True
        try:
            if self.nav.active:
                self.nav.stop("Closing application - stopped.", "muted")
        except Exception:
            pass
        self.pressed.clear()
        try:
            self._robot_stop()
        except Exception:
            pass
        try:
            self.disconnect_serial()
        except Exception:
            pass
        if self._http_stop is not None:
            try:
                self._http_stop.set()
            except Exception:
                pass
            self._http_stop = None
        self._http_active = False
        for timer_name in ("_events_timer", "_control_timer", "_ui_timer"):
            t = getattr(self, timer_name, None)
            if t is not None:
                try:
                    t.stop()
                except Exception:
                    pass
        try:
            self.serial.close()
        except Exception:
            pass
        try:
            self._clear_wp_labels()
        except Exception:
            pass
        try:
            app = getattr(self, "_app", None)
            if app is not None:
                app.removeEventFilter(self)
                self._app = None
        except Exception:
            pass
        event.accept()


# --------------------------------------------------------------------------- #
# Entry point
# --------------------------------------------------------------------------- #
def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "REEMAN SLAM Studio - full desktop app on top of the robot's "
            "onboard SLAM (live map, lidar, pose, map management, relocalization, "
            "manual mapping, autonomous exploration, waypoint navigation)."
        )
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help="Robot IP/host")
    parser.add_argument(
        "--port", default=None,
        help="Serial port (default: auto-detect, prefers COM16)",
    )
    parser.add_argument(
        "--speed", type=int, default=DEFAULT_SPEED,
        help=f"Teleoperation speed % (default {DEFAULT_SPEED})",
    )
    parser.add_argument(
        "--obstacle-distance", type=float, default=DEFAULT_OBSTACLE_DISTANCE,
        help="LiDAR forward obstacle stop distance in metres (default 0.8)",
    )
    parser.add_argument(
        "--robot-radius", type=float, default=DEFAULT_ROBOT_RADIUS,
        help="Robot radius for A* map inflation in metres (default 0.25)",
    )
    parser.add_argument(
        "--no-lidar", action="store_true",
        help="Disable LiDAR obstacle stopping (manual forward motion fails safe; "
             "autonomous navigation/exploration is blocked)",
    )
    parser.add_argument(
        "--no-connect", action="store_true",
        help="Start offline; do not auto-connect HTTP or serial",
    )
    parser.add_argument(
        "--no-serial", action="store_true",
        help="Auto-connect HTTP but do not open the serial port on startup",
    )
    args = parser.parse_args(argv)
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
    app.setApplicationName("REEMAN SLAM Studio")
    try:
        app.setStyle("Fusion")
    except Exception:
        pass
    win = SlamStudioWindow(
        host=args.host,
        port=args.port,
        speed=args.speed,
        obstacle_distance=args.obstacle_distance,
        robot_radius=args.robot_radius,
        no_lidar=bool(args.no_lidar),
        auto_connect=not args.no_connect,
        auto_serial=not args.no_serial,
    )
    win.show()
    return int(app.exec())


if __name__ == "__main__":
    sys.exit(main())



