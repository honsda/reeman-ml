#!/usr/bin/env python3
"""REEMAN arrow-key desktop remote controller (tkinter GUI).

Controls:
    Up / Down      drive forward / backward while held (continuous stream)
    Left / Right   turn left / right while held
    combinations   forward/back takes priority; diagonal driving is not supported
    Space          emergency stop (also a big STOP button)
    + / -          adjust drive/turn speed (1-100, default 35)
    T              invert left/right turn direction (if reversed)
    Esc            stop and quit

Each move[...] command from the robot is only a single timed motion step, so the
controller re-sends the current velocity command continuously at --rate Hz (10 Hz
by default) while any arrow key is held, and sends move[0,0] when stopped.

The robot's serial move[distance,angle] only accepts a straight move OR a turn
(one of distance/angle must be 0; it cannot walk an arc), so diagonal driving is
not supported: only straight forward/backward and turning in place are sent.

Motion is immediate (no ramp): pressing a key jumps straight to the target speed
and releasing it sends move[0,0] instantly.

Lidar obstacle stop: the app turns on the lidar distance report
(switch_lidar[on]) and reads laser[<meters>] frames. While the measured front
distance is below --obstacle-distance (default 0.8 m), straight-ahead forward
motion is blocked, the stop command is streamed continuously while the key stays
held, and a red OBSTACLE AHEAD banner is shown at the top. Reversing and turning
in place remain available so you can back away. Lidar is switched off again on
exit.

Mapping: the "Start Mapping" button sends model:mapping (robot enters mapping
mode, model:2). Drive around with the arrow keys to map the area, then click
"Save Map" which stops the robot, sends save_map, and returns to navigation mode
(model:1). "View Map" fetches the current map image from the robot's HTTP API
(GET /reeman/current_map + POST /download/export_map) and opens it in a zoomable
viewer; the PNG is also saved under ./maps/. The viewer opens automatically after
a map is saved. "Live Lidar" opens a real-time robot-centred lidar plot that polls
/reeman/laser and /reeman/pose about 5 times per second, showing range rings,
obstacle-threshold colouring and the nearest/front distance.

Navigation mode (NAVIGATION (A*) button): pick a saved map PNG from ./maps,
calibrate it (automatically from the live robot pose + laser scan, or manually
with resolution + origin), left-click to drop ordered waypoint nodes, and press
START NAVIGATION. An A* planner on the map's free space (walls/unknown blocked
and inflated by the robot radius) produces a path; the robot follows it over the
serial link with short turn/forward moves using the streamed pose, stops and
replans around obstacles reported by the lidar, and stops immediately on STOP /
Space / manual arrow keys.

The robot streams telemetry continuously on the same COM16 link; this app also
turns on pose streaming (nav:get_pose[on]) while it is open and restores it off
on exit.

Usage:
    python reeman_remote.py
    python reeman_remote.py --speed 40
    python reeman_remote.py --rate 10 --obstacle-distance 0.8
    python reeman_remote.py --host 10.7.101.254   # robot IP for the map viewer
    python reeman_remote.py --dry-run     # preview UI, do not open serial
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import math
import os
import queue
import re
import sys
import threading
import time
import tkinter as tk
import tkinter.ttk as ttk
import urllib.request
from typing import Optional

import serial

from robot_monitor import FrameParser, auto_port, build_frame, decode_payload

try:
    from PIL import Image, ImageTk
    _HAS_PIL = True
except Exception:  # Pillow is optional; Tk 8.6 can still display PNGs
    Image = None  # type: ignore[assignment]
    ImageTk = None  # type: ignore[assignment]
    _HAS_PIL = False

try:
    from reeman_nav import NavMap, path_length, pick_lookahead, wrap_angle
    _HAS_NAV = True
    _NAV_IMPORT_ERR = ""
except Exception as _nav_exc:  # Pillow/numpy missing etc.
    NavMap = None  # type: ignore[assignment]
    _HAS_NAV = False
    _NAV_IMPORT_ERR = str(_nav_exc)

    def wrap_angle(a: float) -> float:
        return (a + math.pi) % (2.0 * math.pi) - math.pi

# Colour palette
BG = "#0f172a"
PANEL = "#1e293b"
TILE = "#334155"
TILE_ACTIVE = "#22c55e"
TILE_STOP = "#b91c1c"
TEXT = "#f8fafc"
MUTED = "#94a3b8"
ACCENT = "#22c55e"
DANGER = "#ef4444"
INFO = "#38bdf8"
WARN = "#f59e0b"

MOTION_KEYS = ("Up", "Down", "Left", "Right")

_POSE_RE = re.compile(
    r"^nav:(?:time_)?pose\[([+-]?\d+(?:\.\d+)?),([+-]?\d+(?:\.\d+)?),([+-]?\d+(?:\.\d+)?)"
)
_MODEL_RE = re.compile(r"^model:(\d+)$")
_LASER_RE = re.compile(r"^laser\[([+-]?\d+(?:\.\d+)?)\]")
_IP_RE = re.compile(r"^ip:([^:]*):(.+)$")
_MODES = {1: "navigation", 2: "mapping", 3: "incremental mapping"}


class RobotLink:
    """Thread-safe serial link with a background reader pushing frame text to a queue."""

    def __init__(self, port: Optional[str] = None, baud: int = 115200, dry_run: bool = False):
        self.dry_run = dry_run
        self.port = port or auto_port()
        self.baud = baud
        self.queue: "queue.Queue[tuple]" = queue.Queue()
        self.sent: list[str] = []
        self._write_lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._parser = FrameParser()
        if not dry_run:
            self._ser = serial.Serial(self.port, baud, timeout=0.05)
            self._running = True
            self._thread = threading.Thread(target=self._reader, daemon=True)
            self._thread.start()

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
            for frame in self._parser.feed(data):
                self.queue.put(("frame", frame.text))

    def send(self, cmd: str) -> None:
        self.sent.append(cmd)
        if self.dry_run:
            return
        try:
            with self._write_lock:
                if self._ser and self._ser.is_open:
                    self._ser.write(build_frame(cmd))
                    self._ser.flush()
        except Exception as exc:
            self.queue.put(("error", str(exc)))

    def close(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._ser is not None:
            try:
                if self._ser.is_open:
                    self._ser.close()
            except Exception:
                pass
            self._ser = None


class RemoteApp:
    def __init__(
        self,
        port: Optional[str] = None,
        baud: int = 115200,
        speed: int = 35,
        rate_hz: float = 10.0,
        obstacle_distance: float = 0.8,
        no_lidar: bool = False,
        robot_host: Optional[str] = None,
        robot_radius: float = 0.25,
        dry_run: bool = False,
    ):
        self.dry_run = dry_run
        self.speed = max(1, min(100, int(speed)))
        self.rate_hz = max(1.0, min(50.0, float(rate_hz)))
        self._send_period = 1.0 / self.rate_hz
        self._last_motion_send = 0.0
        self._motion_job = None
        self.invert_turn = False
        self.pressed: set[str] = set()
        self.last_move_cmd: str = "move[0,0]"
        self.ignore_replies = False

        # Lidar / obstacle state
        self.lidar_enabled = not no_lidar
        self.obstacle_distance = max(0.05, float(obstacle_distance))
        self.lidar_distance: Optional[float] = None
        self.lidar_last_time = 0.0
        self.lidar_stale_s = 3.0
        self.obstacle_blocked = False
        self._lidar_stale_flag = False

        # Mapping state
        self.robot_mode: Optional[int] = None
        self._saving_map = False
        self._mapping_pending = False

        # Map viewer / robot web API state
        self.robot_host = robot_host or "10.7.101.254"
        self._host_locked = robot_host is not None
        self.map_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "maps")
        self._map_fetching = False
        self._map_win = None
        self._map_canvas = None
        self._map_photo = None
        self._map_pil = None
        self._map_png: Optional[bytes] = None
        self._map_name = ""
        self._map_alias = ""
        self._map_path = ""
        self._map_zoom = 2
        self.map_view_name = None
        self.map_view_status = None
        self._map_status_label = None

        # Live lidar viewer state
        self._lidar_win = None
        self._lidar_canvas = None
        self._lidar_polling = False
        self._lidar_stop_evt = None
        self._live_lidar_range = 8.0
        self.serial_pose: Optional[tuple[float, float, float]] = None
        self.serial_pose_time = 0.0
        self._live_lidar_status = None
        self._live_lidar_status_label = None

        # Navigation (A* waypoint autopilot) state
        self.nav_robot_radius = max(0.05, float(robot_radius))
        self._move_done_ts = 0.0
        self._http_pose: Optional[tuple[float, float, float, float]] = None
        self._current_map_name = ""
        self._current_map_alias = ""
        self._nav_win = None
        self._nav_canvas = None
        self._nav_status_var = None
        self._nav_status_label = None
        self._nav_title_var = None
        self._nav_current_var = None
        self._nav_map_var = None
        self._nav_map_combo = None
        self._nav_map: Optional["NavMap"] = None
        self._nav_map_path = ""
        self._nav_map_pil = None
        self._nav_photo = None
        self._nav_photo_key = None
        self._nav_zoom = 2
        self._nav_nodes: list[tuple[float, float]] = []  # pixel coords
        self._nav_path: list[tuple[float, float]] = []   # world waypoints
        self._nav_laser_pts: Optional[list[tuple[float, float]]] = None
        self._nav_laser_ts = 0.0
        self._nav_temp_obs: list[tuple[float, float]] = []
        self._nav_running = False
        self._nav_job = None
        self._nav_periodic_job = None
        self._nav_goal_idx = 0
        self._nav_replans = 0
        self._nav_cmd_sent = 0.0
        self._nav_cmd_until = 0.0
        self._nav_wait_until = 0.0
        self._nav_lidar_stale_since = 0.0
        self._nav_best_dist: Optional[float] = None
        self._nav_progress_ts = 0.0
        self._nav_last_pose: Optional[tuple[float, float, float]] = None
        self._nav_last_pose_change_ts = 0.0
        self._nav_pose_var = None
        self._nav_current_label = None
        self._nav_http_stop_evt: Optional[threading.Event] = None
        self._nav_calib_busy = False
        self._nav_calib_res_var = None
        self._nav_calib_ox_var = None
        self._nav_calib_oy_var = None
        self._nav_start_btn = None
        self._nav_stop_btn = None

        self.link = RobotLink(port=port, baud=baud, dry_run=dry_run)
        self.port_name = self.link.port

        self.root = tk.Tk()
        self.root.title(f"REEMAN Remote Control - {self.port_name} @ {baud}")
        self.root.configure(bg=BG)
        self.root.geometry("980x740")
        self.root.minsize(920, 700)

        self._build_ui()
        self._bind_keys()
        self._update_lidar_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        # Startup handshake (all read-only / pose stream enable)
        if not self.dry_run:
            self.link.send("nav:get_pose[on]")
            if self.lidar_enabled:
                self.link.send("switch_lidar[on]")
            self.link.send("keep_connect")
            self.link.send("hostname:get")
            self.link.send("model:request")
            self.link.send("ip:request")

        self._last_heartbeat = time.time()
        self._poll_job = self.root.after(50, self._poll)
        self._heartbeat_job = self.root.after(5000, self._heartbeat)
        self._motion_job = self.root.after(int(self._send_period * 1000), self._motion_tick)
        self.root.after(50, self._grab_focus)

    # ------------------------------------------------------------------ #
    # UI construction
    # ------------------------------------------------------------------ #
    def _panel(self, parent, **kw):
        return tk.Frame(parent, bg=PANEL, bd=0, highlightthickness=1,
                        highlightbackground="#334155", **kw)

    def _section_label(self, parent, text, fg=MUTED):
        return tk.Label(parent, text=text, bg=PANEL, fg=fg, font=("Segoe UI", 9, "bold"),
                        anchor="w")

    def _build_ui(self) -> None:
        # Header bar
        header = tk.Frame(self.root, bg=BG)
        header.pack(fill="x", padx=16, pady=(12, 6))
        tk.Label(header, text="REEMAN REMOTE CONTROL", bg=BG, fg=TEXT,
                 font=("Segoe UI", 16, "bold")).pack(side="left")
        self.conn_label = tk.Label(
            header,
            text=("DRY RUN (no robot)" if self.dry_run else f"CONNECTED  {self.port_name} @ 115200"),
            bg=BG, fg=(WARN if self.dry_run else ACCENT), font=("Consolas", 10, "bold"))
        self.conn_label.pack(side="right")

        # Prominent top banner: obstacle prevention status / warning
        self.obstacle_banner = tk.Label(
            self.root, text="", bg="#1e293b", fg=MUTED, anchor="w", padx=12, pady=7,
            font=("Segoe UI", 11, "bold"),
        )
        self.obstacle_banner.pack(fill="x", padx=16, pady=(0, 6))

        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True, padx=16, pady=(4, 8))
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        # ---------------- Left: drive pad ----------------
        left = self._panel(body)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        tk.Label(left, text="DRIVE", bg=PANEL, fg=TEXT,
                 font=("Segoe UI", 12, "bold")).pack(anchor="w", padx=14, pady=(12, 2))
        tk.Label(left, text="Hold arrow keys to drive continuously; release to stop",
                 bg=PANEL, fg=MUTED, font=("Segoe UI", 9)).pack(anchor="w", padx=14)

        pad = tk.Frame(left, bg=PANEL)
        pad.pack(pady=(12, 6))
        for c in range(3):
            pad.columnconfigure(c, weight=1, uniform="pad")
        for r in range(3):
            pad.rowconfigure(r, weight=1, uniform="pad")

        tile_font = ("Segoe UI Symbol", 30, "bold")
        tile_kw = dict(width=4, height=1, font=tile_font, bg=TILE, fg=TEXT,
                       relief="flat", bd=0)

        self.up_tile = tk.Label(pad, text="\u25b2", **tile_kw)
        self.up_tile.grid(row=0, column=1, padx=5, pady=5, sticky="nsew")
        self.left_tile = tk.Label(pad, text="\u25c0", **tile_kw)
        self.left_tile.grid(row=1, column=0, padx=5, pady=5, sticky="nsew")
        self.right_tile = tk.Label(pad, text="\u25b6", **tile_kw)
        self.right_tile.grid(row=1, column=2, padx=5, pady=5, sticky="nsew")
        self.down_tile = tk.Label(pad, text="\u25bc", **tile_kw)
        self.down_tile.grid(row=2, column=1, padx=5, pady=5, sticky="nsew")

        self.state_tile = tk.Label(pad, text="IDLE", bg=PANEL, fg=MUTED,
                                   font=("Segoe UI", 11, "bold"), width=8, height=3)
        self.state_tile.grid(row=1, column=1, padx=5, pady=5, sticky="nsew")
        tk.Label(pad, text="\u2191", bg=PANEL, fg="#475569",
                 font=("Segoe UI", 9)).grid(row=0, column=2)
        tk.Label(pad, text="\u2193", bg=PANEL, fg="#475569",
                 font=("Segoe UI", 9)).grid(row=2, column=2)

        # Speed controls
        speed_row = tk.Frame(left, bg=PANEL)
        speed_row.pack(fill="x", padx=16, pady=(8, 2))
        tk.Label(speed_row, text="Speed:", bg=PANEL, fg=MUTED,
                 font=("Segoe UI", 10)).pack(side="left")
        tk.Button(speed_row, text=" - ", command=lambda: self.change_speed(-5),
                  bg=TILE, fg=TEXT, activebackground="#475569", activeforeground=TEXT,
                  relief="flat", font=("Consolas", 12, "bold"), width=3,
                  takefocus=0).pack(side="left", padx=(8, 4))
        self.speed_label = tk.Label(speed_row, text=f"{self.speed}%", bg=PANEL, fg=TEXT,
                                    font=("Consolas", 15, "bold"), width=5)
        self.speed_label.pack(side="left")
        tk.Button(speed_row, text=" + ", command=lambda: self.change_speed(5),
                  bg=TILE, fg=TEXT, activebackground="#475569", activeforeground=TEXT,
                  relief="flat", font=("Consolas", 12, "bold"), width=3,
                  takefocus=0).pack(side="left", padx=(4, 8))
        tk.Label(speed_row, text="(+ / - keys)", bg=PANEL, fg=MUTED,
                 font=("Segoe UI", 8)).pack(side="left")

        self.turn_label = tk.Label(left, text="Turn direction: normal (L = left, R = right)",
                                   bg=PANEL, fg=MUTED, font=("Segoe UI", 9))
        self.turn_label.pack(anchor="w", padx=16, pady=(4, 0))

        # Stop button
        self.stop_btn = tk.Button(
            left, text="STOP  (Space)", command=self.emergency_stop,
            bg=TILE_STOP, fg="white", activebackground="#dc2626", activeforeground="white",
            relief="flat", font=("Segoe UI", 14, "bold"), height=2, takefocus=0,
        )
        self.stop_btn.pack(fill="x", padx=16, pady=(10, 8))

        self.cmd_label = tk.Label(left, text="command: move[0,0] (idle)",
                                  bg=PANEL, fg=INFO, font=("Consolas", 10))
        self.cmd_label.pack(anchor="w", padx=16, pady=(0, 6))

        # Mapping controls
        tk.Frame(left, bg="#334155", height=1).pack(fill="x", padx=16, pady=(4, 6))
        map_row = tk.Frame(left, bg=PANEL)
        map_row.pack(fill="x", padx=16, pady=(0, 2))
        self.map_btn = tk.Button(
            map_row, text="START MAPPING", command=self.start_mapping,
            bg="#2563eb", fg="white", activebackground="#3b82f6", activeforeground="white",
            relief="flat", font=("Segoe UI", 10, "bold"), height=2, takefocus=0,
        )
        self.map_btn.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.save_btn = tk.Button(
            map_row, text="SAVE MAP", command=self.save_map,
            bg=TILE, fg=MUTED, activebackground="#475569", activeforeground=TEXT,
            relief="flat", font=("Segoe UI", 10, "bold"), height=2, takefocus=0,
            state="disabled",
        )
        self.save_btn.pack(side="left", fill="x", expand=True, padx=(4, 0))
        view_row = tk.Frame(left, bg=PANEL)
        view_row.pack(fill="x", padx=16, pady=(4, 0))
        self.view_map_btn = tk.Button(
            view_row, text="VIEW MAP", command=self.view_map,
            bg="#0f766e", fg="white", activebackground="#14b8a6", activeforeground="white",
            relief="flat", font=("Segoe UI", 10, "bold"), height=1, takefocus=0,
        )
        self.view_map_btn.pack(side="left", fill="x", expand=True, padx=(0, 4))
        self.live_lidar_btn = tk.Button(
            view_row, text="LIVE LIDAR", command=self.open_live_lidar,
            bg="#7c3aed", fg="white", activebackground="#8b5cf6", activeforeground="white",
            relief="flat", font=("Segoe UI", 10, "bold"), height=1, takefocus=0,
        )
        self.live_lidar_btn.pack(side="left", fill="x", expand=True, padx=(4, 0))
        nav_row = tk.Frame(left, bg=PANEL)
        nav_row.pack(fill="x", padx=16, pady=(4, 0))
        self.nav_btn = tk.Button(
            nav_row, text="NAVIGATION (A*)", command=self.open_navigation,
            bg="#b45309", fg="white", activebackground="#d97706", activeforeground="white",
            relief="flat", font=("Segoe UI", 10, "bold"), height=1, takefocus=0,
        )
        self.nav_btn.pack(side="left", fill="x", expand=True)
        self.map_status_var = tk.StringVar(value="mode: --")
        self.map_status_label = tk.Label(
            left, textvariable=self.map_status_var, bg=PANEL, fg=MUTED, anchor="w",
            justify="left", wraplength=400, font=("Segoe UI", 9),
        )
        self.map_status_label.pack(fill="x", padx=16, pady=(2, 10))

        # ---------------- Right: telemetry ----------------
        right = self._panel(body)
        right.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        tk.Label(right, text="TELEMETRY", bg=PANEL, fg=TEXT,
                 font=("Segoe UI", 12, "bold")).pack(anchor="w", padx=14, pady=(12, 4))

        # Pose block
        pose_box = tk.Frame(right, bg=BG)
        pose_box.pack(fill="x", padx=14, pady=(2, 8))
        self.pose_x = tk.StringVar(value="--")
        self.pose_y = tk.StringVar(value="--")
        self.pose_h = tk.StringVar(value="--")
        self.pose_deg = tk.StringVar(value="--")
        for col, (title, var) in enumerate(
            (("X (m)", self.pose_x), ("Y (m)", self.pose_y), ("HEADING", self.pose_h))
        ):
            box = tk.Frame(pose_box, bg=BG)
            box.grid(row=0, column=col, sticky="w", padx=(0, 16))
            tk.Label(box, text=title, bg=BG, fg=MUTED, font=("Segoe UI", 8, "bold")).pack(anchor="w")
            tk.Label(box, textvariable=var, bg=BG, fg=ACCENT,
                     font=("Consolas", 17, "bold")).pack(anchor="w")
        tk.Label(pose_box, textvariable=self.pose_deg, bg=BG, fg=MUTED,
                 font=("Consolas", 9)).grid(row=1, column=0, columnspan=3, sticky="w")

        # Lidar / front obstacle banner
        self.lidar_var = tk.StringVar(
            value=("lidar: disabled" if not self.lidar_enabled else "lidar: waiting for data...")
        )
        self.lidar_label = tk.Label(
            right, textvariable=self.lidar_var, bg=BG, fg=INFO, anchor="w",
            font=("Consolas", 11, "bold"), padx=10, pady=6,
        )
        self.lidar_label.pack(fill="x", padx=14, pady=(0, 6))

        # Info block
        self.info_host = tk.StringVar(value="--")
        self.info_mode = tk.StringVar(value="--")
        self.info_ip = tk.StringVar(value="--")
        self.info_reply = tk.StringVar(value="")
        for label, var in (
            ("robot", self.info_host),
            ("mode", self.info_mode),
            ("network", self.info_ip),
        ):
            row = tk.Frame(right, bg=PANEL)
            row.pack(fill="x", padx=14, pady=1)
            tk.Label(row, text=label, bg=PANEL, fg=MUTED, width=8, anchor="w",
                     font=("Segoe UI", 9)).pack(side="left")
            tk.Label(row, textvariable=var, bg=PANEL, fg=TEXT, anchor="w",
                     font=("Consolas", 9)).pack(side="left", fill="x", expand=True)

        tk.Frame(right, bg="#334155", height=1).pack(fill="x", padx=14, pady=(8, 6))

        # Live telemetry lines
        self.tel_battery = tk.StringVar(value="--")
        self.tel_wheel = tk.StringVar(value="--")
        self.tel_current = tk.StringVar(value="--")
        self.tel_sensors = tk.StringVar(value="--")
        self.tel_fitness = tk.StringVar(value="--")
        self.tel_core = tk.StringVar(value="--")

        tel_grid = tk.Frame(right, bg=PANEL)
        tel_grid.pack(fill="both", expand=True, padx=14, pady=(0, 8))
        tel_grid.columnconfigure(1, weight=1)
        rows = (
            ("battery", self.tel_battery),
            ("sensors", self.tel_sensors),
            ("wheel", self.tel_wheel),
            ("current", self.tel_current),
            ("core", self.tel_core),
            ("fitness", self.tel_fitness),
        )
        for r, (name, var) in enumerate(rows):
            tk.Label(tel_grid, text=name, bg=PANEL, fg=MUTED, anchor="nw", width=8,
                     font=("Segoe UI", 9)).grid(row=r, column=0, sticky="nw", pady=2)
            tk.Label(tel_grid, textvariable=var, bg=PANEL, fg=TEXT, anchor="nw",
                     justify="left", wraplength=370,
                     font=("Consolas", 9)).grid(row=r, column=1, sticky="nw", pady=2)

        self.last_reply_label = tk.Label(right, textvariable=self.info_reply, bg=PANEL,
                                         fg=WARN, anchor="w", font=("Consolas", 8))
        self.last_reply_label.pack(fill="x", padx=14, pady=(0, 8))

        # Footer legend
        footer = tk.Label(
            self.root,
            text="\u2191 Forward   \u2193 Backward   \u2190 / \u2192 Turn   Space STOP   "
                 "+/- Speed   T Invert turn   Esc Quit",
            bg=BG, fg=MUTED, font=("Segoe UI", 9),
        )
        footer.pack(fill="x", padx=16, pady=(0, 10))

    def _bind_keys(self) -> None:
        self.root.bind_all("<KeyPress>", self.on_key_press)
        self.root.bind_all("<KeyRelease>", self.on_key_release)
        self.root.bind("<FocusOut>", self.on_focus_out)
        self.root.bind("<Escape>", lambda e: self.on_close())

    def _grab_focus(self) -> None:
        try:
            self.root.focus_force()
        except tk.TclError:
            pass

    # ------------------------------------------------------------------ #
    # Key handling
    # ------------------------------------------------------------------ #
    def on_focus_out(self, event) -> None:
        # Safety: stop immediately if the window loses focus while active.
        if event.widget is self.root and (self.pressed or self.last_move_cmd != "move[0,0]"):
            self.emergency_stop()

    def on_key_press(self, event) -> Optional[str]:
        key = event.keysym
        if key in MOTION_KEYS and self._nav_running:
            # Manual takeover: stop the autopilot before any manual motion.
            # The arrow key press is swallowed; press it again to drive manually.
            self.stop_navigation(
                "Autopilot stopped - manual control (press an arrow key again to drive)"
            )
            return "break"
        if key in MOTION_KEYS:
            if key not in self.pressed:
                self.pressed.add(key)
                self._apply_motion()
            return "break"
        if key == "space":
            self.emergency_stop()
            return "break"
        if key in ("plus", "equal", "KP_Add"):
            self.change_speed(5)
            return "break"
        if key in ("minus", "KP_Subtract"):
            self.change_speed(-5)
            return "break"
        if key in ("t", "T"):
            self.invert_turn = not self.invert_turn
            self.turn_label.config(
                text="Turn direction: INVERTED (L = right, R = left)"
                if self.invert_turn
                else "Turn direction: normal (L = left, R = right)",
                fg=(WARN if self.invert_turn else MUTED),
            )
            self._apply_motion()
            return "break"
        return None

    def on_key_release(self, event) -> Optional[str]:
        key = event.keysym
        if key in MOTION_KEYS:
            self.pressed.discard(key)
            self._apply_motion()
            return "break"
        return None

    # ------------------------------------------------------------------ #
    # Motion logic
    # ------------------------------------------------------------------ #
    def _target_velocity(self) -> tuple[float, float]:
        up = "Up" in self.pressed
        down = "Down" in self.pressed
        left = "Left" in self.pressed
        right = "Right" in self.pressed
        speed = self.speed

        linear = 0
        if up and not down:
            linear = speed
        elif down and not up:
            linear = -speed

        turn_dir = 0
        if left and not right:
            turn_dir = 1
        elif right and not left:
            turn_dir = -1
        if self.invert_turn:
            turn_dir = -turn_dir
        angular = turn_dir * speed
        # No diagonal: move[distance,angle] accepts only straight OR turn, so
        # when a forward/back key is held it takes priority over turn keys.
        if linear != 0:
            angular = 0
        return linear, angular

    def _obstacle_in_front(self) -> bool:
        """True when fresh lidar data says something is closer than the threshold."""
        if not self.lidar_enabled or self.lidar_distance is None:
            return False
        if time.time() - self.lidar_last_time > self.lidar_stale_s:
            return False
        return self.lidar_distance < self.obstacle_distance

    def _compute_command(self) -> str:
        """Instant command for the currently held keys (with obstacle block)."""
        linear, angular = self._target_velocity()
        if linear > 0 and self._obstacle_in_front():
            linear = 0
            if not self.obstacle_blocked:
                self.obstacle_blocked = True
                self._update_lidar_ui(force_stop=True)
        else:
            self.obstacle_blocked = False
        return f"move[{linear},{angular}]"

    def _apply_motion(self) -> None:
        """Send the velocity immediately (key change / speed change / turn flip)."""
        cmd = self._compute_command()
        if cmd == "move[0,0]":
            self._send_stop()
        else:
            self.link.send(cmd)
            self.last_move_cmd = cmd
            self._last_motion_send = time.time()
            self._refresh_visuals(cmd)

    def _motion_tick(self) -> None:
        """Continuously re-send the held velocity command at --rate Hz."""
        if self.pressed:
            cmd = self._compute_command()
            if cmd == "move[0,0]":
                if self.obstacle_blocked:
                    # Keep streaming stop while forward is held against an obstacle.
                    now = time.time()
                    if (self.last_move_cmd != "move[0,0]"
                            or now - self._last_motion_send >= self._send_period):
                        self.link.send("move[0,0]")
                        self.last_move_cmd = "move[0,0]"
                        self._last_motion_send = now
                    self._refresh_visuals(cmd)
                else:
                    self._send_stop()
            else:
                now = time.time()
                if now - self._last_motion_send >= self._send_period:
                    self.link.send(cmd)
                    self.last_move_cmd = cmd
                    self._last_motion_send = now
                    self._refresh_visuals(cmd)
        elif self.last_move_cmd != "move[0,0]":
            self._send_stop()
        self._motion_job = self.root.after(
            max(5, int(self._send_period * 1000 / 2)), self._motion_tick
        )

    def _send_stop(self) -> None:
        if self.last_move_cmd != "move[0,0]":
            self.link.send("move[0,0]")
            self.last_move_cmd = "move[0,0]"
        self._refresh_visuals("move[0,0]")

    def emergency_stop(self) -> None:
        if self._nav_running:
            self.stop_navigation("Emergency stop - navigation cancelled")
        self.pressed.clear()
        self._send_stop()
        self._grab_focus()

    def change_speed(self, delta: int) -> None:
        self.speed = max(1, min(100, self.speed + delta))
        self.speed_label.config(text=f"{self.speed}%")
        if self.pressed:
            self._apply_motion()
        self._grab_focus()

    # ------------------------------------------------------------------ #
    # Lidar display and mapping actions
    # ------------------------------------------------------------------ #
    def _set_obstacle_banner(self, text: str, fg: str, bg: str) -> None:
        try:
            self.obstacle_banner.config(text=text, fg=fg, bg=bg)
        except (AttributeError, tk.TclError):
            pass

    def _update_lidar_ui(self, force_stop: bool = False) -> None:
        if not self.lidar_enabled:
            self.lidar_var.set("lidar: disabled")
            self.lidar_label.config(fg=MUTED, bg=BG)
            self._set_obstacle_banner(
                "OBSTACLE PREVENTION OFF (--no-lidar)", MUTED, "#1e293b"
            )
            return
        if self.lidar_distance is None:
            self._set_obstacle_banner(
                "OBSTACLE PREVENTION ON - waiting for lidar front distance...", WARN, "#1e293b"
            )
            return
        if time.time() - self.lidar_last_time > self.lidar_stale_s:
            self.lidar_var.set("lidar: no data (stale)")
            self.lidar_label.config(fg=WARN, bg=BG)
            self._set_obstacle_banner(
                "LIDAR NO DATA (stale) - obstacle prevention inactive", WARN, "#1e293b"
            )
            return
        d = self.lidar_distance
        if d < self.obstacle_distance:
            self.lidar_var.set(
                f"OBSTACLE AHEAD  {d:.2f} m  (limit {self.obstacle_distance:.2f} m) - forward blocked"
            )
            self.lidar_label.config(fg="#ffffff", bg="#7f1d1d")
            self._set_obstacle_banner(
                f"OBSTACLE AHEAD  {d:.2f} m  -  FORWARD BLOCKED  (auto-stop below {self.obstacle_distance:.2f} m)",
                "#ffffff", "#7f1d1d",
            )
        else:
            self.lidar_var.set(
                f"lidar front: {d:.2f} m  (clear, stop below {self.obstacle_distance:.2f} m)"
            )
            self.lidar_label.config(fg=ACCENT, bg=BG)
            self._set_obstacle_banner(
                f"OBSTACLE PREVENTION ON  -  front {d:.2f} m  -  straight forward stops below {self.obstacle_distance:.2f} m (turn to steer)",
                "#86efac", "#052e16",
            )

    def start_mapping(self) -> None:
        self.pressed.clear()
        self._send_stop()
        self._saving_map = False
        self._mapping_pending = True
        self.map_status_var.set("Switching to mapping mode...")
        self.map_status_label.config(fg=WARN)
        self.link.send("model:mapping")
        self._grab_focus()

    def save_map(self) -> None:
        if self.robot_mode != 2:
            self.map_status_var.set("Not in mapping mode: click START MAPPING first.")
            self.map_status_label.config(fg=WARN)
            return
        self.pressed.clear()
        self._send_stop()
        self._saving_map = True
        self._mapping_pending = False
        self.save_btn.config(state="disabled", bg=TILE, fg=MUTED)
        self.map_status_var.set("Stopping robot and saving map...")
        self.map_status_label.config(fg=WARN)
        self.link.send("save_map")
        self._grab_focus()

    # ------------------------------------------------------------------ #
    # Map viewer (robot web API over HTTP)
    # ------------------------------------------------------------------ #
    def view_map(self) -> None:
        """Fetch the current map image from the robot and show it in a viewer window."""
        if self._map_fetching:
            return
        self._map_fetching = True
        self._ensure_map_window()
        try:
            self.view_map_btn.config(text="LOADING MAP...", state="disabled")
        except tk.TclError:
            pass
        self._set_map_view_status(
            f"Loading map from http://{self.robot_host} ...", WARN
        )
        threading.Thread(target=self._fetch_map_worker, daemon=True).start()

    def _fetch_map_worker(self) -> None:
        base = f"http://{self.robot_host}"
        try:
            with urllib.request.urlopen(base + "/reeman/current_map", timeout=6) as resp:
                cm = json.loads(resp.read().decode("utf-8", "replace"))
            name = str(cm.get("name") or "")
            alias = str(cm.get("alias") or "")
            target = name or alias
            if not target:
                raise RuntimeError("robot reports no current map")
            body = json.dumps({"name": target}).encode("utf-8")
            req = urllib.request.Request(
                base + "/download/export_map", data=body, method="POST",
                headers={"Content-Type": "application/json"},
            )
            with urllib.request.urlopen(req, timeout=25) as resp:
                data = resp.read()
            if not data.startswith(b"\x89PNG\r\n\x1a\n"):
                raise RuntimeError("exported map is not a PNG image")
            os.makedirs(self.map_dir, exist_ok=True)
            safe = re.sub(r"[^A-Za-z0-9_.-]+", "_", (alias or name))[:80] or "map"
            path = os.path.join(self.map_dir, f"{safe}.png")
            with open(path, "wb") as fh:
                fh.write(data)
            self.link.queue.put(("map_ok", (name, alias, path, data)))
        except Exception as exc:
            self.link.queue.put(("map_err", f"{type(exc).__name__}: {exc}"))

    def _set_map_view_status(self, text: str, fg=MUTED) -> None:
        if self.map_view_status is not None:
            self.map_view_status.set(text)
            if self._map_status_label is not None:
                try:
                    self._map_status_label.config(fg=fg)
                except tk.TclError:
                    pass

    def _ensure_map_window(self) -> None:
        if self._map_win is not None:
            try:
                if self._map_win.winfo_exists():
                    self._map_win.deiconify()
                    self._map_win.lift()
                    return
            except tk.TclError:
                pass
        win = tk.Toplevel(self.root)
        self._map_win = win
        win.title("REEMAN Map Viewer")
        win.configure(bg=BG)
        win.geometry("800x820")
        win.minsize(700, 760)

        header = tk.Frame(win, bg=BG)
        header.pack(fill="x", padx=14, pady=(10, 2))
        tk.Label(header, text="MAP VIEWER", bg=BG, fg=TEXT,
                 font=("Segoe UI", 14, "bold")).pack(side="left")
        self.map_view_name = tk.StringVar(value="current map")
        tk.Label(header, textvariable=self.map_view_name, bg=BG, fg=ACCENT,
                 font=("Consolas", 10)).pack(side="right")

        controls = tk.Frame(win, bg=BG)
        controls.pack(fill="x", padx=14, pady=(6, 4))
        btn_kw = dict(bg=TILE, fg=TEXT, activebackground="#475569", activeforeground=TEXT,
                      relief="flat", font=("Segoe UI", 10, "bold"), takefocus=0)
        tk.Button(controls, text="Zoom -", command=lambda: self._map_zoom_step(-1),
                  width=8, **btn_kw).pack(side="left", padx=(0, 4))
        tk.Button(controls, text="Zoom +", command=lambda: self._map_zoom_step(1),
                  width=8, **btn_kw).pack(side="left", padx=(0, 4))
        tk.Button(controls, text="Fit", command=self._map_zoom_fit,
                  width=6, **btn_kw).pack(side="left", padx=(0, 4))
        tk.Button(controls, text="Refresh", command=self.view_map,
                  bg="#0f766e", fg="white", activebackground="#14b8a6",
                  activeforeground="white", relief="flat",
                  font=("Segoe UI", 10, "bold"), width=10, takefocus=0).pack(side="right")

        self._map_canvas = tk.Canvas(
            win, width=760, height=640, bg="#0b1220",
            highlightthickness=1, highlightbackground="#334155",
        )
        self._map_canvas.pack(padx=14, pady=(4, 6))

        self.map_view_status = tk.StringVar(value="")
        self._map_status_label = tk.Label(
            win, textvariable=self.map_view_status, bg=BG, fg=MUTED,
            justify="left", anchor="w", wraplength=760,
            font=("Consolas", 9),
        )
        self._map_status_label.pack(fill="x", padx=14, pady=(0, 10))

        # Keep arrow/space keys from driving the robot while the viewer has focus.
        win.bind("<KeyPress>", self._map_key_handler)
        win.bind("<KeyRelease>", lambda e: "break")
        win.protocol("WM_DELETE_WINDOW", self._close_map_window)

    def _map_key_handler(self, event) -> str:
        if event.keysym == "Escape":
            self._close_map_window()
        return "break"

    def _close_map_window(self) -> None:
        win, self._map_win = self._map_win, None
        self._map_canvas = None
        self._map_photo = None
        self._map_status_label = None
        self.map_view_name = None
        self.map_view_status = None
        if win is not None:
            try:
                win.destroy()
            except tk.TclError:
                pass

    def _on_map_loaded(self, payload) -> None:
        self._map_fetching = False
        try:
            self.view_map_btn.config(text="VIEW MAP", state="normal")
        except tk.TclError:
            pass
        name, alias, path, data = payload
        self._map_name, self._map_alias = name, alias
        self._map_path, self._map_png = path, data
        self._ensure_map_window()
        if _HAS_PIL:
            try:
                self._map_pil = Image.open(io.BytesIO(data)).convert("RGB")
            except Exception:
                self._map_pil = None
        else:
            self._map_pil = None
        if self.map_view_name is not None:
            label = alias if alias else name
            if alias and name:
                label = f"{alias}  ({name[:12]}...)" if len(name) > 12 else f"{alias}  ({name})"
            self.map_view_name.set(label)
            try:
                if self._map_win is not None:
                    self._map_win.title(f"REEMAN Map Viewer - {label}")
            except tk.TclError:
                pass
        self._map_zoom_fit(redraw=False)
        self._redraw_map()

    def _on_map_error(self, msg: str) -> None:
        self._map_fetching = False
        try:
            self.view_map_btn.config(text="VIEW MAP", state="normal")
        except tk.TclError:
            pass
        self._set_map_view_status(
            f"Could not load map from http://{self.robot_host}: {msg}", DANGER
        )
        try:
            self.map_status_var.set(f"View map failed: {msg}")
            self.map_status_label.config(fg=WARN)
        except tk.TclError:
            pass

    def _map_pixel_size(self) -> tuple[int, int]:
        if self._map_pil is not None:
            return self._map_pil.size
        if self._map_png is not None and len(self._map_png) >= 24:
            w = int.from_bytes(self._map_png[16:20], "big")
            h = int.from_bytes(self._map_png[20:24], "big")
            return w, h
        return 0, 0

    def _map_zoom_fit(self, redraw: bool = True) -> None:
        w, h = self._map_pixel_size()
        if w <= 0 or h <= 0 or self._map_canvas is None:
            return
        cw = int(self._map_canvas.cget("width"))
        ch = int(self._map_canvas.cget("height"))
        fit = max(1, int(min((cw - 16) / w, (ch - 16) / h)))
        self._map_zoom = max(1, min(8, fit))
        if redraw:
            self._redraw_map()

    def _map_zoom_step(self, delta: int) -> None:
        self._map_zoom = max(1, min(8, self._map_zoom + delta))
        self._redraw_map()

    def _redraw_map(self) -> None:
        if self._map_canvas is None or self._map_png is None:
            return
        z = self._map_zoom
        try:
            if self._map_pil is not None:
                w, h = self._map_pil.size
                resized = self._map_pil.resize((max(1, w * z), max(1, h * z)),
                                               Image.NEAREST)
                photo = ImageTk.PhotoImage(resized)
            else:
                photo = tk.PhotoImage(
                    data=base64.b64encode(self._map_png).decode("ascii")
                )
                if z > 1:
                    photo = photo.zoom(z)
        except Exception as exc:
            self._set_map_view_status(f"Could not display map image: {exc}", DANGER)
            return
        self._map_photo = photo
        cw = int(self._map_canvas.cget("width"))
        ch = int(self._map_canvas.cget("height"))
        self._map_canvas.delete("all")
        self._map_canvas.create_image(cw // 2, ch // 2, anchor="center", image=photo)

        w, h = self._map_pixel_size()
        note = ""
        if self.robot_mode == 2:
            note = ("\nMapping mode is still active: click SAVE MAP to save the latest "
                    "scan and refresh this view.")
        self._set_map_view_status(
            f"map: {self._map_alias or self._map_name}\n"
            f"size: {w} x {h} px    zoom: {z}x\n"
            f"saved PNG: {self._map_path}{note}",
            WARN if note else ACCENT,
        )

    # ------------------------------------------------------------------ #
    # Live lidar viewer (robot web API /reeman/laser + /reeman/pose)
    # ------------------------------------------------------------------ #
    def open_live_lidar(self) -> None:
        """Open a live, continuously updating lidar scatter view around the robot."""
        if self._lidar_win is not None:
            try:
                if self._lidar_win.winfo_exists():
                    self._lidar_win.deiconify()
                    self._lidar_win.lift()
                    return
            except tk.TclError:
                pass
        win = tk.Toplevel(self.root)
        self._lidar_win = win
        win.title("REEMAN Live Lidar")
        win.configure(bg=BG)
        win.geometry("800x820")
        win.minsize(700, 760)

        header = tk.Frame(win, bg=BG)
        header.pack(fill="x", padx=14, pady=(10, 2))
        tk.Label(header, text="LIVE LIDAR", bg=BG, fg=TEXT,
                 font=("Segoe UI", 14, "bold")).pack(side="left")
        tk.Label(header, text="robot centred  |  heading up", bg=BG, fg=MUTED,
                 font=("Consolas", 9)).pack(side="right")

        controls = tk.Frame(win, bg=BG)
        controls.pack(fill="x", padx=14, pady=(6, 4))
        btn_kw = dict(bg=TILE, fg=TEXT, activebackground="#475569", activeforeground=TEXT,
                      relief="flat", font=("Segoe UI", 10, "bold"), takefocus=0)
        tk.Button(controls, text="Range -", command=lambda: self._live_range_step(-2.0),
                  width=8, **btn_kw).pack(side="left", padx=(0, 4))
        tk.Button(controls, text="Range +", command=lambda: self._live_range_step(2.0),
                  width=8, **btn_kw).pack(side="left", padx=(0, 4))
        self.live_range_label = tk.StringVar(value=f"{self._live_lidar_range:g} m")
        tk.Label(controls, textvariable=self.live_range_label, bg=BG, fg=ACCENT,
                 font=("Consolas", 10, "bold"), width=7).pack(side="left")
        tk.Button(controls, text="Close", command=self._close_live_lidar,
                  bg=TILE_STOP, fg="white", activebackground="#dc2626",
                  activeforeground="white", relief="flat",
                  font=("Segoe UI", 10, "bold"), width=8, takefocus=0).pack(side="right")

        self._lidar_canvas = tk.Canvas(
            win, width=760, height=640, bg="#0b1220",
            highlightthickness=1, highlightbackground="#334155",
        )
        self._lidar_canvas.pack(padx=14, pady=(4, 6))

        self._live_lidar_status = tk.StringVar(value="Connecting to lidar...")
        self._live_lidar_status_label = tk.Label(
            win, textvariable=self._live_lidar_status, bg=BG, fg=MUTED,
            justify="left", anchor="w", wraplength=760,
            font=("Consolas", 9),
        )
        self._live_lidar_status_label.pack(fill="x", padx=14, pady=(0, 10))

        win.bind("<KeyPress>", self._live_key_handler)
        win.bind("<KeyRelease>", lambda e: "break")
        win.protocol("WM_DELETE_WINDOW", self._close_live_lidar)

        if not self._lidar_polling:
            self._lidar_polling = True
            stop_evt = threading.Event()
            self._lidar_stop_evt = stop_evt
            threading.Thread(target=self._live_lidar_loop, args=(stop_evt,),
                             daemon=True).start()

    def _live_key_handler(self, event) -> str:
        if event.keysym == "Escape":
            self._close_live_lidar()
        return "break"

    def _close_live_lidar(self) -> None:
        self._lidar_polling = False
        evt = getattr(self, "_lidar_stop_evt", None)
        if evt is not None:
            evt.set()
        self._lidar_stop_evt = None
        win, self._lidar_win = self._lidar_win, None
        self._lidar_canvas = None
        self._live_lidar_status = None
        self._live_lidar_status_label = None
        if win is not None:
            try:
                win.destroy()
            except tk.TclError:
                pass

    def _live_range_step(self, delta: float) -> None:
        self._live_lidar_range = max(2.0, min(20.0, self._live_lidar_range + delta))
        if hasattr(self, "live_range_label") and self.live_range_label is not None:
            try:
                self.live_range_label.set(f"{self._live_lidar_range:g} m")
            except tk.TclError:
                pass

    def _set_live_lidar_status(self, text: str, fg=MUTED) -> None:
        if self._live_lidar_status is not None:
            self._live_lidar_status.set(text)
            if self._live_lidar_status_label is not None:
                try:
                    self._live_lidar_status_label.config(fg=fg)
                except tk.TclError:
                    pass

    def _live_lidar_loop(self, stop_evt: threading.Event) -> None:
        base = f"http://{self.robot_host}"
        while not stop_evt.is_set():
            try:
                with urllib.request.urlopen(base + "/reeman/laser", timeout=2) as resp:
                    laser = json.loads(resp.read().decode("utf-8", "replace"))
                sp = self.serial_pose
                if sp is not None:
                    pose = {"x": sp[0], "y": sp[1], "theta": sp[2]}
                else:
                    with urllib.request.urlopen(base + "/reeman/pose", timeout=2) as resp:
                        pose = json.loads(resp.read().decode("utf-8", "replace"))
                pts = laser.get("coordinates") or []
                if not stop_evt.is_set():
                    self.link.queue.put(("lidar_live", (pts, pose, time.time())))
                stop_evt.wait(0.05)
            except Exception as exc:
                if not stop_evt.is_set():
                    self.link.queue.put(("lidar_live_err",
                                         f"{type(exc).__name__}: {exc}"))
                stop_evt.wait(0.4)

    def _on_lidar_live(self, payload) -> None:
        if self._lidar_win is None or self._lidar_canvas is None:
            return
        pts, pose, ts = payload
        try:
            self._draw_live_lidar(pts, pose, ts)
        except tk.TclError:
            pass

    def _draw_live_lidar(self, pts, pose, ts: float) -> None:
        canvas = self._lidar_canvas
        if canvas is None:
            return
        cw, ch = 760, 640
        cx, cy = cw // 2, ch // 2
        R = min(cw, ch) // 2 - 28
        max_range = self._live_lidar_range
        scale = R / max_range
        thresh = self.obstacle_distance

        try:
            px = float(pose.get("x", 0.0))
            py = float(pose.get("y", 0.0))
            th = float(pose.get("theta", 0.0))
        except Exception:
            px = py = th = 0.0

        canvas.delete("all")

        # Range rings
        step = 1 if max_range <= 5 else 2 if max_range <= 10 else 5
        r = step
        while r < max_range + 1e-6:
            rad = r * scale
            canvas.create_oval(cx - rad, cy - rad, cx + rad, cy + rad,
                               outline="#1e293b", width=1)
            canvas.create_text(cx + 4, cy - rad + 8, text=f"{r:g}m", anchor="w",
                               fill="#64748b", font=("Consolas", 8))
            r += step
        canvas.create_oval(cx - R, cy - R, cx + R, cy + R,
                           outline="#334155", width=2)
        # Heading / front cone lines
        canvas.create_line(cx, cy, cx, cy - R, fill="#334155", dash=(4, 4))
        cone = math.radians(15.0)
        for sgn in (-1, 1):
            x2 = cx + sgn * math.sin(cone) * R
            y2 = cy - math.cos(cone) * R
            canvas.create_line(cx, cy, x2, y2, fill="#334155", dash=(2, 5))
        canvas.create_text(cx, 16, text="FRONT", fill="#64748b",
                           font=("Consolas", 9, "bold"))

        c, s = math.cos(th), math.sin(th)
        shown = 0
        front_min: Optional[float] = None
        nearest: Optional[float] = None
        for pt in pts:
            try:
                x, y = float(pt[0]), float(pt[1])
            except Exception:
                continue
            dx, dy = x - px, y - py
            fwd = dx * c + dy * s
            left = -dx * s + dy * c
            dist = math.hypot(fwd, left)
            if dist > max_range:
                continue
            shown += 1
            if nearest is None or dist < nearest:
                nearest = dist
            ang = abs(math.degrees(math.atan2(left, fwd)))
            in_front = fwd > 0 and ang <= 15.0
            if in_front and (front_min is None or dist < front_min):
                front_min = dist
            sx = cx - left * scale
            sy = cy - fwd * scale
            if in_front and dist < thresh:
                color = "#ef4444"
                dot = 2.4
            elif dist < thresh:
                color = "#f59e0b"
                dot = 2.0
            elif dist < thresh * 2:
                color = "#facc15"
                dot = 1.8
            else:
                color = "#38bdf8"
                dot = 1.6
            canvas.create_oval(sx - dot, sy - dot, sx + dot, sy + dot,
                               fill=color, outline=color)

        # Robot marker (triangle pointing up)
        canvas.create_polygon(cx, cy - 11, cx - 8, cy + 9, cx, cy + 4, cx + 8, cy + 9,
                              fill="#22c55e", outline="#052e16", width=2)
        canvas.create_oval(cx - 2, cy - 2, cx + 2, cy + 2, fill="#052e16", outline="")

        obstacle = front_min is not None and front_min < thresh
        front_txt = f"{front_min:.2f} m" if front_min is not None else "--"
        near_txt = f"{nearest:.2f} m" if nearest is not None else "--"
        stamp = time.strftime("%H:%M:%S", time.localtime(ts))
        lines = [
            f"points shown: {shown}/{len(pts)}   nearest: {near_txt}   "
            f"front (cast within +/-15 deg): {front_txt}",
            f"pose: x={px:.2f}  y={py:.2f}  heading={math.degrees(th):.1f} deg   "
            f"range: {max_range:g} m   updated: {stamp}",
        ]
        if obstacle:
            lines.insert(0, f"OBSTACLE AHEAD: {front_min:.2f} m < {thresh:.2f} m limit - forward blocked")
        self._set_live_lidar_status("\n".join(lines), DANGER if obstacle else ACCENT)

    # ------------------------------------------------------------------ #
    # Navigation mode (A* on a saved map + serial autopilot)
    # ------------------------------------------------------------------ #
    def open_navigation(self) -> None:
        """Open the A* navigation window (select map, place nodes, drive)."""
        if not _HAS_NAV:
            self.map_status_var.set(f"Navigation unavailable: {_NAV_IMPORT_ERR}")
            self.map_status_label.config(fg=DANGER)
            return
        if self._nav_win is not None:
            try:
                if self._nav_win.winfo_exists():
                    self._nav_win.deiconify()
                    self._nav_win.lift()
                    return
            except tk.TclError:
                pass
        self.pressed.clear()
        self._send_stop()
        self._current_map_name = ""
        self._current_map_alias = ""

        win = tk.Toplevel(self.root)
        self._nav_win = win
        win.title("REEMAN Navigation (A*)")
        win.configure(bg=BG)
        win.geometry("880x900")
        win.minsize(820, 840)
        win.protocol("WM_DELETE_WINDOW", self._close_nav_window)

        header = tk.Frame(win, bg=BG)
        header.pack(fill="x", padx=14, pady=(10, 2))
        tk.Label(header, text="NAVIGATION (A*)", bg=BG, fg=TEXT,
                 font=("Segoe UI", 14, "bold")).pack(side="left")
        self._nav_title_var = tk.StringVar(value="no map")
        tk.Label(header, textvariable=self._nav_title_var, bg=BG, fg=ACCENT,
                 font=("Consolas", 9)).pack(side="right")

        # Map selection row
        map_row = tk.Frame(win, bg=BG)
        map_row.pack(fill="x", padx=14, pady=(6, 2))
        tk.Label(map_row, text="Map:", bg=BG, fg=MUTED,
                 font=("Segoe UI", 10)).pack(side="left")
        self._nav_map_var = tk.StringVar(value="")
        self._nav_map_combo = ttk.Combobox(
            map_row, textvariable=self._nav_map_var, state="readonly",
            width=34, font=("Consolas", 9),
        )
        self._nav_map_combo.pack(side="left", padx=(6, 4))
        self._nav_map_combo.bind("<<ComboboxSelected>>",
                                 lambda e: self._nav_on_map_selected())
        btn_kw = dict(bg=TILE, fg=TEXT, activebackground="#475569",
                      activeforeground=TEXT, relief="flat",
                      font=("Segoe UI", 9, "bold"), takefocus=0)
        tk.Button(map_row, text="Reload list", command=self._nav_refresh_map_list,
                  **btn_kw).pack(side="left", padx=2)
        tk.Button(map_row, text="Auto-calibrate", command=self._nav_calibrate_auto,
                  bg="#0f766e", fg="white", activebackground="#14b8a6",
                  activeforeground="white", relief="flat",
                  font=("Segoe UI", 9, "bold"), takefocus=0).pack(side="right")

        self._nav_current_var = tk.StringVar(value="robot current map: --")
        self._nav_current_label = tk.Label(
            win, textvariable=self._nav_current_var, bg=BG, fg=MUTED,
            anchor="w", font=("Consolas", 9),
        )
        self._nav_current_label.pack(fill="x", padx=14)

        # Manual calibration row
        cal_row = tk.Frame(win, bg=BG)
        cal_row.pack(fill="x", padx=14, pady=(4, 2))
        tk.Label(cal_row, text="Calibration  res(m/px):", bg=BG, fg=MUTED,
                 font=("Segoe UI", 9)).pack(side="left")
        self._nav_calib_res_var = tk.StringVar(value="")
        self._nav_calib_ox_var = tk.StringVar(value="")
        self._nav_calib_oy_var = tk.StringVar(value="")
        for var, lbl, w in ((self._nav_calib_res_var, None, 7),
                            (self._nav_calib_ox_var, " origin_x:", 8),
                            (self._nav_calib_oy_var, " origin_y(top):", 8)):
            if lbl:
                tk.Label(cal_row, text=lbl, bg=BG, fg=MUTED,
                         font=("Segoe UI", 9)).pack(side="left")
            tk.Entry(cal_row, textvariable=var, width=w, bg=PANEL, fg=TEXT,
                     insertbackground=TEXT, relief="flat",
                     font=("Consolas", 9)).pack(side="left", padx=(3, 3))
        tk.Button(cal_row, text="Apply calib", command=self._nav_apply_manual_calib,
                  **btn_kw).pack(side="left", padx=4)

        # Canvas with scrollbars
        canvas_frame = tk.Frame(win, bg=BG)
        canvas_frame.pack(fill="both", expand=True, padx=14, pady=(4, 2))
        self._nav_canvas = tk.Canvas(
            canvas_frame, width=820, height=560, bg="#0b1220",
            highlightthickness=1, highlightbackground="#334155",
        )
        vsb = tk.Scrollbar(canvas_frame, orient="vertical",
                           command=self._nav_canvas.yview)
        hsb = tk.Scrollbar(canvas_frame, orient="horizontal",
                           command=self._nav_canvas.xview)
        self._nav_canvas.configure(yscrollcommand=vsb.set, xscrollcommand=hsb.set)
        self._nav_canvas.grid(row=0, column=0, sticky="nsew")
        vsb.grid(row=0, column=1, sticky="ns")
        hsb.grid(row=1, column=0, sticky="ew")
        canvas_frame.rowconfigure(0, weight=1)
        canvas_frame.columnconfigure(0, weight=1)
        self._nav_canvas.bind("<Button-1>", self._nav_on_click)
        self._nav_canvas.bind("<Button-3>", self._nav_on_right_click)

        # Controls row
        ctl = tk.Frame(win, bg=BG)
        ctl.pack(fill="x", padx=14, pady=(4, 2))
        tk.Button(ctl, text="Zoom -", command=lambda: self._nav_zoom_step(-1),
                  width=7, **btn_kw).pack(side="left", padx=(0, 3))
        tk.Button(ctl, text="Zoom +", command=lambda: self._nav_zoom_step(1),
                  width=7, **btn_kw).pack(side="left", padx=(0, 3))
        tk.Button(ctl, text="Fit", command=self._nav_zoom_fit,
                  width=5, **btn_kw).pack(side="left", padx=(0, 3))
        tk.Button(ctl, text="Undo node", command=self._nav_undo_node,
                  **btn_kw).pack(side="left", padx=(10, 3))
        tk.Button(ctl, text="Clear nodes", command=self._nav_clear_nodes,
                  **btn_kw).pack(side="left", padx=(0, 3))
        tk.Button(ctl, text="Plan (A*)", command=self._nav_plan_preview,
                  bg="#2563eb", fg="white", activebackground="#3b82f6",
                  activeforeground="white", relief="flat",
                  font=("Segoe UI", 9, "bold"), takefocus=0).pack(side="right", padx=(3, 0))
        self._nav_stop_btn = tk.Button(
            ctl, text="STOP", command=lambda: self.stop_navigation("Stopped by user"),
            bg=TILE_STOP, fg="white", activebackground="#dc2626",
            activeforeground="white", relief="flat",
            font=("Segoe UI", 10, "bold"), width=7, takefocus=0,
        )
        self._nav_stop_btn.pack(side="right", padx=(3, 3))
        self._nav_start_btn = tk.Button(
            ctl, text="START NAVIGATION", command=self.start_navigation,
            bg="#16a34a", fg="white", activebackground="#22c55e",
            activeforeground="white", relief="flat",
            font=("Segoe UI", 10, "bold"), takefocus=0,
        )
        self._nav_start_btn.pack(side="right", padx=(3, 3))

        self._nav_pose_var = tk.StringVar(value="pose: --")
        tk.Label(win, textvariable=self._nav_pose_var, bg=BG, fg=INFO,
                 anchor="w", font=("Consolas", 9)).pack(fill="x", padx=14, pady=(2, 0))

        self._nav_status_var = tk.StringVar(value="")
        self._nav_status_label = tk.Label(
            win, textvariable=self._nav_status_var, bg=BG, fg=MUTED,
            justify="left", anchor="w", wraplength=830,
            font=("Consolas", 9),
        )
        self._nav_status_label.pack(fill="x", padx=14, pady=(2, 8))

        win.bind("<Escape>", lambda e: (self._close_nav_window(), "break")[1])

        # Start HTTP pose poller while the navigation window is open.
        self._start_nav_http_poller()
        self._nav_refresh_map_list()
        self._nav_fetch_current_map_async()
        self._nav_set_status(
            "Click on the map to add waypoint nodes (left-click add, "
            "right-click removes nearest). Calibrate the map first if needed.",
            MUTED,
        )
        self._nav_periodic()

    def _close_nav_window(self) -> None:
        if self._nav_running:
            self.stop_navigation("Navigation window closed - stopped")
        if self._nav_http_stop_evt is not None:
            self._nav_http_stop_evt.set()
            self._nav_http_stop_evt = None
        for job in (self._nav_periodic_job,):
            if job is not None:
                try:
                    self.root.after_cancel(job)
                except Exception:
                    pass
        self._nav_periodic_job = None
        self._nav_win = None
        # Keep _nav_map and nodes so reopening restores the session.
        self._nav_canvas = None
        self._nav_photo = None
        self._nav_photo_key = None

    def _nav_set_status(self, text: str, fg: str = MUTED) -> None:
        if self._nav_status_var is not None:
            self._nav_status_var.set(text)
        if self._nav_status_label is not None:
            try:
                self._nav_status_label.config(fg=fg)
            except tk.TclError:
                pass

    def _nav_refresh_map_list(self) -> None:
        try:
            names = sorted(
                (f for f in os.listdir(self.map_dir) if f.lower().endswith(".png")),
                key=lambda f: os.path.getmtime(os.path.join(self.map_dir, f)),
                reverse=True,
            )
        except OSError:
            names = []
        stems = [os.path.splitext(f)[0] for f in names]
        if self._nav_map_combo is not None:
            self._nav_map_combo["values"] = stems
        current = self._nav_map_var.get() if self._nav_map_var is not None else ""
        if not stems:
            self._nav_set_status(
                f"No saved maps found in {self.map_dir}. Use SAVE MAP / VIEW MAP first.",
                WARN,
            )
            return
        if current not in stems:
            # Prefer the robot's current map if present, else newest.
            pick = stems[0]
            if self._current_map_name and self._current_map_name in stems:
                pick = self._current_map_name
            elif self._current_map_alias and self._current_map_alias in stems:
                pick = self._current_map_alias
            if self._nav_map_var is not None:
                self._nav_map_var.set(pick)
            self._nav_load_map(os.path.join(self.map_dir, pick + ".png"))
        else:
            self._redraw_nav()

    def _nav_on_map_selected(self) -> None:
        if self._nav_running:
            self._nav_map_var.set(os.path.splitext(os.path.basename(self._nav_map_path))[0])
            self._nav_set_status("Stop navigation before switching maps.", WARN)
            return
        stem = self._nav_map_var.get()
        path = os.path.join(self.map_dir, stem + ".png")
        if os.path.exists(path) and path != self._nav_map_path:
            self._nav_load_map(path)
            self._nav_fetch_current_map_async()

    def _nav_load_map(self, path: str) -> None:
        try:
            map_ = NavMap(path)
        except Exception as exc:
            self._nav_set_status(f"Could not load map: {type(exc).__name__}: {exc}", DANGER)
            return
        self._nav_map = map_
        self._nav_map_path = path
        self._nav_map_pil = map_.image
        self._nav_nodes = []
        self._nav_path = []
        self._nav_laser_pts = None
        self._nav_temp_obs = []
        self._nav_zoom_fit(redraw=False)
        if map_.calibrated and self._nav_calib_res_var is not None:
            self._nav_calib_res_var.set(f"{map_.resolution:.4f}")
            self._nav_calib_ox_var.set(f"{map_.origin_x:.2f}")
            self._nav_calib_oy_var.set(f"{map_.origin_y:.2f}")
        elif self._nav_calib_res_var is not None:
            self._nav_calib_res_var.set("")
            self._nav_calib_ox_var.set("")
            self._nav_calib_oy_var.set("")
        if self._nav_title_var is not None:
            self._nav_title_var.set(f"{map_.name}  {map_.w}x{map_.h}px  zoom {self._nav_zoom}x")
        self._update_nav_current_label()
        if map_.calibrated:
            self._nav_set_status(
                f"Loaded {map_.name} ({map_.w}x{map_.h} px), calibrated "
                f"res={map_.resolution:.4f} m/px. Left-click to add nodes.",
                ACCENT,
            )
        else:
            self._nav_set_status(
                f"Loaded {map_.name} ({map_.w}x{map_.h} px) - NOT calibrated. "
                "Click Auto-calibrate with the robot online on this map, or enter "
                "resolution / origin_x / origin_y(top) and click Apply calib.",
                WARN,
            )
        self._redraw_nav()

    def _nav_zoom_fit(self, redraw: bool = True) -> None:
        if self._nav_map is not None and self._nav_canvas is not None:
            cw = int(self._nav_canvas.cget("width")) - 16
            ch = int(self._nav_canvas.cget("height")) - 16
            fit = min(cw // self._nav_map.w, ch // self._nav_map.h)
            self._nav_zoom = max(1, min(6, fit))
        if redraw:
            self._nav_redraw_base()
            self._redraw_nav()

    def _nav_zoom_step(self, delta: int) -> None:
        self._nav_zoom = max(1, min(8, self._nav_zoom + delta))
        self._redraw_nav()

    def _nav_redraw_base(self) -> None:
        if self._nav_title_var is not None and self._nav_map is not None:
            self._nav_title_var.set(
                f"{self._nav_map.name}  {self._nav_map.w}x{self._nav_map.h}px  "
                f"zoom {self._nav_zoom}x"
            )

    def _nav_pick_free_pixel(self, px: float, py: float,
                             max_r: int = 14) -> Optional[tuple[int, int]]:
        """Snap a clicked pixel to the nearest free (light) map pixel."""
        map_ = self._nav_map
        if map_ is None:
            return None
        c, r = int(round(px)), int(round(py))
        if c < 0 or c >= map_.w or r < 0 or r >= map_.h:
            return None
        if map_.free[r, c]:
            return c, r
        best = None
        best_d2 = INF = float("inf")
        for rad in range(1, max_r + 1):
            for dr in range(-rad, rad + 1):
                for dc in (-rad, rad) if abs(dr) != rad else range(-rad, rad + 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < map_.h and 0 <= cc < map_.w and map_.free[rr, cc]:
                        d2 = dr * dr + dc * dc
                        if d2 < best_d2:
                            best_d2, best = d2, (cc, rr)
            if best is not None and best_d2 <= rad * rad:
                return best
        return best

    def _nav_canvas_pixel(self, event) -> Optional[tuple[float, float]]:
        if self._nav_canvas is None or self._nav_map is None:
            return None
        cx = self._nav_canvas.canvasx(event.x)
        cy = self._nav_canvas.canvasy(event.y)
        px = (cx - 8.0) / self._nav_zoom
        py = (cy - 8.0) / self._nav_zoom
        if 0 <= px < self._nav_map.w and 0 <= py < self._nav_map.h:
            return px, py
        return None

    def _nav_on_click(self, event) -> None:
        if self._nav_map is None:
            return
        if self._nav_running:
            self._nav_set_status("Stop navigation before editing nodes.", WARN)
            return
        if not self._nav_map.calibrated:
            self._nav_set_status(
                "Map is not calibrated - run Auto-calibrate or enter the calibration first.",
                WARN,
            )
            return
        p = self._nav_canvas_pixel(event)
        if p is None:
            return
        snapped = self._nav_pick_free_pixel(*p)
        if snapped is None:
            self._nav_set_status("Clicked outside free space - pick a white/light area.", WARN)
            return
        npx, npy = float(snapped[0]), float(snapped[1])
        self._nav_nodes.append((npx, npy))
        self._nav_path = []
        wx, wy = self._nav_map.pixel_to_world(npx, npy)
        self._redraw_nav()
        self._nav_set_status(
            f"Added node {len(self._nav_nodes)} at pixel ({npx:.0f},{npy:.0f}) = "
            f"world ({wx:.2f}, {wy:.2f}) m.",
            ACCENT,
        )

    def _nav_on_right_click(self, event) -> None:
        if self._nav_map is None or not self._nav_nodes or self._nav_running:
            return
        p = self._nav_canvas_pixel(event)
        if p is None:
            return
        px, py = p
        idx, best = None, 14.0 / max(1, self._nav_zoom)
        for i, (nx, ny) in enumerate(self._nav_nodes):
            d = math.hypot(nx - px, ny - py)
            if d <= max(best, 0.25):
                idx, best = i, d
        if idx is None:
            idx = len(self._nav_nodes) - 1
        self._nav_nodes.pop(idx)
        self._nav_path = []
        self._redraw_nav()
        self._nav_set_status(f"Removed node; {len(self._nav_nodes)} remaining.", MUTED)

    def _nav_undo_node(self) -> None:
        if self._nav_running or not self._nav_nodes:
            return
        self._nav_nodes.pop()
        self._nav_path = []
        self._redraw_nav()
        self._nav_set_status(f"Undo: {len(self._nav_nodes)} node(s) remain.", MUTED)

    def _nav_clear_nodes(self) -> None:
        if self._nav_running:
            return
        self._nav_nodes = []
        self._nav_path = []
        self._nav_temp_obs = []
        self._redraw_nav()
        self._nav_set_status("Nodes cleared.", MUTED)

    def _nav_apply_manual_calib(self) -> None:
        if self._nav_map is None:
            return
        try:
            res = float(self._nav_calib_res_var.get())
            ox = float(self._nav_calib_ox_var.get())
            oy = float(self._nav_calib_oy_var.get())
            if res <= 0:
                raise ValueError("resolution must be > 0")
            self._nav_map.set_calibration(res, ox, oy, save=True)
        except Exception as exc:
            self._nav_set_status(f"Invalid calibration values: {exc}", DANGER)
            return
        self._nav_path = []
        self._redraw_nav()
        self._nav_set_status(
            f"Calibration saved: res={res:.4f} m/px, origin_x={ox:.2f}, "
            f"origin_y(top)={oy:.2f}.",
            ACCENT,
        )

    def _start_nav_http_poller(self) -> None:
        if self.dry_run:
            return
        if self._nav_http_stop_evt is not None:
            return
        stop_evt = threading.Event()
        self._nav_http_stop_evt = stop_evt

        def worker() -> None:
            base = f"http://{self.robot_host}"
            while not stop_evt.is_set():
                try:
                    with urllib.request.urlopen(base + "/reeman/pose", timeout=2) as resp:
                        pj = json.loads(resp.read().decode("utf-8", "replace"))
                    self.link.queue.put((
                        "nav_pose",
                        (float(pj["x"]), float(pj["y"]),
                         float(pj.get("theta", 0.0)), time.time()),
                    ))
                except Exception:
                    pass
                stop_evt.wait(0.4)

        threading.Thread(target=worker, daemon=True).start()

    def _nav_fetch_current_map_async(self) -> None:
        if self.dry_run:
            self._on_current_map_info(("", ""))
            return
        base = f"http://{self.robot_host}"

        def worker() -> None:
            try:
                with urllib.request.urlopen(base + "/reeman/current_map", timeout=3) as resp:
                    cm = json.loads(resp.read().decode("utf-8", "replace"))
                self.link.queue.put((
                    "nav_current_map",
                    (str(cm.get("name") or ""), str(cm.get("alias") or "")),
                ))
            except Exception:
                self.link.queue.put(("nav_current_map", None))

        threading.Thread(target=worker, daemon=True).start()

    def _on_current_map_info(self, payload) -> None:
        if payload is None:
            self._current_map_name = ""
            self._current_map_alias = ""
        else:
            self._current_map_name, self._current_map_alias = payload
        self._update_nav_current_label()

    def _update_nav_current_label(self) -> None:
        if self._nav_current_var is None or self._nav_current_label is None:
            return
        if self.dry_run:
            self._nav_current_var.set("robot current map: (dry run)")
            return
        if not self._current_map_name and not self._current_map_alias:
            self._nav_current_var.set("robot current map: (unreachable/unknown)")
            try:
                self._nav_current_label.config(fg=WARN)
            except tk.TclError:
                pass
            return
        stem = ""
        if self._nav_map is not None:
            stem = os.path.splitext(os.path.basename(self._nav_map_path))[0]
        match = stem and stem in (self._current_map_name, self._current_map_alias)
        name = self._current_map_name or self._current_map_alias
        alias = self._current_map_alias
        extra = f" ({alias})" if alias and alias != name else ""
        if match:
            self._nav_current_var.set(f"robot current map: {name}{extra}  |  SELECTED MAP MATCHES")
            fg = ACCENT
        else:
            self._nav_current_var.set(
                f"robot current map: {name}{extra}  |  selected '{stem}' does NOT match"
            )
            fg = WARN
        try:
            self._nav_current_label.config(fg=fg)
        except tk.TclError:
            pass

    def _nav_calibrate_auto(self) -> None:
        if self._nav_map is None:
            self._nav_set_status("Load a map first.", WARN)
            return
        if self.dry_run:
            self._nav_set_status(
                "Auto-calibrate needs the real robot (dry-run has no pose/scan).",
                WARN,
            )
            return
        if self._nav_calib_busy:
            return
        self._nav_calib_busy = True
        map_path = self._nav_map_path
        self._nav_set_status(
            "Auto-calibrating: fetching robot pose + laser scan and fitting the map...",
            WARN,
        )

        def worker() -> None:
            base = f"http://{self.robot_host}"
            try:
                with urllib.request.urlopen(base + "/reeman/current_map", timeout=4) as resp:
                    cm = json.loads(resp.read().decode("utf-8", "replace"))
                cname = str(cm.get("name") or "")
                calias = str(cm.get("alias") or "")
                self.link.queue.put(("nav_current_map", (cname, calias)))
                stem = os.path.splitext(os.path.basename(map_path))[0]
                if cname and stem not in (cname, calias):
                    self.link.queue.put(("nav_calib", (
                        False,
                        f"Auto-calibrate only works on the robot's current map "
                        f"({cname}); selected map is '{stem}'. Switch the robot's "
                        f"map or calibrate manually.",
                    )))
                    return
                with urllib.request.urlopen(base + "/reeman/pose", timeout=4) as resp:
                    pj = json.loads(resp.read().decode("utf-8", "replace"))
                pose = (float(pj["x"]), float(pj["y"]), float(pj.get("theta", 0.0)))
                with urllib.request.urlopen(base + "/reeman/laser", timeout=6) as resp:
                    lj = json.loads(resp.read().decode("utf-8", "replace"))
                pts = [(float(p[0]), float(p[1]))
                       for p in (lj.get("coordinates") or [])
                       if isinstance(p, (list, tuple)) and len(p) >= 2]
                if len(pts) < 12:
                    self.link.queue.put(("nav_calib", (
                        False, "Laser scan has too few points to calibrate the map.",
                    )))
                    return
                m = NavMap(map_path)
                fit = m.calibrate(pose, pts)
                if fit is None:
                    self.link.queue.put(("nav_calib", (
                        False,
                        "Auto-calibration could not align the laser scan with the "
                        "map walls. Use manual calibration (res / origin_x / "
                        "origin_y) or try a map with clearer walls.",
                    )))
                    return
                self.link.queue.put(("nav_calib", (True, (map_path, fit, pts))))
            except Exception as exc:
                self.link.queue.put(("nav_calib", (
                    False, f"Auto-calibrate failed: {type(exc).__name__}: {exc}",
                )))

        threading.Thread(target=worker, daemon=True).start()

    def _on_nav_calib_result(self, payload) -> None:
        self._nav_calib_busy = False
        ok, data = payload
        if not ok:
            self._nav_set_status(str(data), WARN)
            return
        map_path, fit, pts = data
        if self._nav_map is None or map_path != self._nav_map_path:
            return
        try:
            self._nav_map.set_calibration(
                fit["resolution"], fit["origin_x"], fit["origin_y"], save=True
            )
        except Exception as exc:
            self._nav_set_status(f"Could not apply calibration: {exc}", DANGER)
            return
        if self._nav_calib_res_var is not None:
            self._nav_calib_res_var.set(f"{fit['resolution']:.4f}")
            self._nav_calib_ox_var.set(f"{fit['origin_x']:.2f}")
            self._nav_calib_oy_var.set(f"{fit['origin_y']:.2f}")
        self._nav_laser_pts = pts
        self._nav_laser_ts = time.time()
        self._nav_path = []
        self._update_nav_current_label()
        self._redraw_nav()
        self._nav_set_status(
            f"Auto-calibrated: res={fit['resolution']:.4f} m/px, "
            f"origin_x={fit['origin_x']:.2f}, origin_y(top)={fit['origin_y']:.2f}, "
            f"fit error={fit['score']:.2f} px. Saved to map calib JSON. "
            f"Blue/red dots are the live scan - check they line up with the walls.",
            ACCENT,
        )

    # ---- navigation geometry / planning helpers ---- #
    def _nav_get_pose(self) -> Optional[tuple[float, float, float]]:
        now = time.time()
        if self.serial_pose is not None and (
            self.dry_run or now - self.serial_pose_time <= 1.0
        ):
            return self.serial_pose
        if self._http_pose is not None and now - self._http_pose[3] <= 2.5:
            return self._http_pose[:3]
        return None

    def _nav_nodes_world(self) -> list[tuple[float, float]]:
        if self._nav_map is None or not self._nav_map.calibrated:
            return []
        return [self._nav_map.pixel_to_world(nx, ny) for nx, ny in self._nav_nodes]

    def _nav_extra_mask(self):
        if self._nav_map is None or not self._nav_temp_obs:
            return None
        return self._nav_map.extra_obstacle_mask(
            self._nav_temp_obs, self.nav_robot_radius + 0.15
        )

    def _nav_plan_route(self, start: tuple[float, float],
                        nodes_world: list[tuple[float, float]],
                        use_temp_obs: bool = True):
        assert self._nav_map is not None
        extra = self._nav_extra_mask() if use_temp_obs else None
        cur = (float(start[0]), float(start[1]))
        full: list[tuple[float, float]] = []
        for idx, goal in enumerate(nodes_world):
            leg = self._nav_map.plan(cur, goal, self.nav_robot_radius, extra)
            if leg is None:
                return None, idx
            full.extend(leg if not full else leg[1:])
            cur = goal
        return full, None

    def _nav_plan_preview(self) -> bool:
        if self._nav_running:
            return True
        if self._nav_map is None:
            self._nav_set_status("Load a map first.", WARN)
            return False
        if not self._nav_map.calibrated:
            self._nav_set_status("Calibrate the map before planning.", WARN)
            return False
        if not self._nav_nodes:
            self._nav_set_status("Add at least one node on the map (left-click).", WARN)
            return False
        pose = self._nav_get_pose()
        if pose is None:
            self._nav_set_status(
                "No robot pose available yet (check serial connection / nav pose stream).",
                WARN,
            )
            return False
        nodes_world = self._nav_nodes_world()
        full, failed = self._nav_plan_route(pose, nodes_world)
        if full is None:
            self._nav_path = []
            self._redraw_nav()
            self._nav_set_status(
                f"No A* path to node {failed + 1}: blocked by walls/unknown area "
                f"(or too close to an obstacle for robot radius "
                f"{self.nav_robot_radius:.2f} m).",
                DANGER,
            )
            return False
        self._nav_path = full
        self._redraw_nav()
        self._nav_set_status(
            f"A* path planned: {path_length(full):.2f} m through "
            f"{len(nodes_world)} node(s). Click START NAVIGATION to drive.",
            ACCENT,
        )
        return True

    # ---- autopilot execution (serial) ---- #
    def _nav_send(self, cmd: str) -> None:
        self.link.send(cmd)
        self.last_move_cmd = cmd
        self._refresh_visuals(cmd)

    def _nav_send_stop(self) -> None:
        self.link.send("move[0,0]")
        self.last_move_cmd = "move[0,0]"
        self._refresh_visuals("move[0,0]")

    def _nav_plan_leg(self, pose: tuple[float, float, float]) -> Optional[list[tuple[float, float]]]:
        nodes_world = self._nav_nodes_world()
        if self._nav_goal_idx >= len(nodes_world):
            return None
        extra = self._nav_extra_mask()
        path = self._nav_map.plan(
            (pose[0], pose[1]), nodes_world[self._nav_goal_idx],
            self.nav_robot_radius, extra,
        )
        self._nav_path = path or []
        return path

    def start_navigation(self) -> None:
        if self._nav_running or not _HAS_NAV:
            return
        if self._nav_map is None:
            self._nav_set_status("Load a map first.", WARN)
            return
        if not self._nav_map.calibrated:
            self._nav_set_status("Map is not calibrated - cannot navigate.", WARN)
            return
        if not self._nav_nodes:
            self._nav_set_status("Add at least one node on the map first.", WARN)
            return
        if self.robot_mode == 2:
            self._nav_set_status(
                "Robot is in mapping mode - click SAVE MAP to return to navigation "
                "mode first.",
                DANGER,
            )
            return
        stem = os.path.splitext(os.path.basename(self._nav_map_path))[0]
        if self._current_map_name and stem not in (
            self._current_map_name, self._current_map_alias
        ):
            self._nav_set_status(
                f"Selected map '{stem}' is not the robot's current map "
                f"'{self._current_map_name}'. Switch the robot to this map or "
                f"select the current map.",
                DANGER,
            )
            return
        pose = self._nav_get_pose()
        if pose is None:
            self._nav_set_status(
                "No robot pose available (serial nav pose stream or HTTP /reeman/pose).",
                DANGER,
            )
            return
        if self.lidar_enabled and (
            self.lidar_distance is None
            or time.time() - self.lidar_last_time > self.lidar_stale_s
        ):
            self._nav_set_status(
                "Waiting for lidar data - navigation needs fresh lidar for obstacle "
                "avoidance. Try START again in a moment.",
                WARN,
            )
            return

        self.pressed.clear()
        self._nav_send_stop()
        self._nav_temp_obs = []
        self._nav_replans = 0
        self._nav_goal_idx = 0
        self._nav_best_dist = None
        self._nav_progress_ts = time.time()
        self._nav_last_pose = pose
        self._nav_last_pose_change_ts = time.time()
        self._nav_lidar_stale_since = 0.0
        self._nav_cmd_sent = 0.0
        self._nav_cmd_until = 0.0
        self._nav_wait_until = time.time() + 0.15
        leg = self._nav_plan_leg(pose)
        if leg is None:
            self._nav_set_status(
                f"No A* path from the robot's current position to node 1.", DANGER
            )
            return
        self._nav_running = True
        try:
            if self._nav_start_btn is not None:
                self._nav_start_btn.config(state="disabled", bg=TILE, fg=MUTED)
        except tk.TclError:
            pass
        self._nav_set_status(
            f"Navigating to node 1/{len(self._nav_nodes)} "
            f"({path_length(leg):.2f} m leg)...  Press STOP or Space to cancel.",
            ACCENT,
        )
        self._redraw_nav()
        if self._nav_job is not None:
            try:
                self.root.after_cancel(self._nav_job)
            except Exception:
                pass
        self._nav_job = self.root.after(120, self._nav_tick)

    def _nav_tick(self) -> None:
        if not self._nav_running:
            return
        try:
            self._nav_step()
        except Exception as exc:
            self.stop_navigation(f"Navigation error: {type(exc).__name__}: {exc}")
            return
        if self._nav_running:
            self._nav_job = self.root.after(120, self._nav_tick)

    def _nav_step(self) -> None:
        map_ = self._nav_map
        if map_ is None or not map_.calibrated:
            self.stop_navigation("Map is no longer calibrated - stopped.")
            return
        now = time.time()
        pose = self._nav_get_pose()
        if pose is None:
            self.stop_navigation("Lost robot pose - stopped for safety.")
            return
        x, y, th = pose

        # Watchdog: robot must actually move/turn when commanded.
        if self._nav_last_pose is not None:
            lx, ly, lth = self._nav_last_pose
            if (math.hypot(x - lx, y - ly) > 0.03
                    or abs(wrap_angle(th - lth)) > 0.05):
                self._nav_last_pose_change_ts = now
        self._nav_last_pose = pose
        if now - self._nav_last_pose_change_ts > 10.0 and now >= self._nav_cmd_until:
            self.stop_navigation("Robot is not moving (stalled) - navigation stopped.")
            return

        # Lidar freshness + obstacle check (serial lidar, same as manual mode).
        if self.lidar_enabled:
            fresh = (self.lidar_distance is not None
                     and now - self.lidar_last_time <= 2.0)
            if not fresh:
                self._nav_send_stop()
                if self._nav_lidar_stale_since == 0.0:
                    self._nav_lidar_stale_since = now
                self._nav_set_status(
                    "Waiting for fresh lidar data - holding stop...", WARN
                )
                if now - self._nav_lidar_stale_since > 3.0:
                    self.stop_navigation("Lidar data stale - stopped for safety.")
                return
            self._nav_lidar_stale_since = 0.0

        nodes_world = self._nav_nodes_world()
        if self._nav_goal_idx >= len(nodes_world):
            self._nav_finish("Arrived. Navigation complete.")
            return
        node = nodes_world[self._nav_goal_idx]
        dist_node = math.hypot(node[0] - x, node[1] - y)
        if dist_node <= 0.15:
            self._nav_send_stop()
            self._nav_goal_idx += 1
            self._nav_replans = 0
            self._nav_best_dist = None
            self._nav_cmd_until = 0.0
            if self._nav_goal_idx >= len(nodes_world):
                self._nav_finish(
                    f"Arrived at final node {len(nodes_world)}. Navigation complete."
                )
                return
            self._nav_temp_obs = []
            leg = self._nav_plan_leg(pose)
            if leg is None:
                self.stop_navigation(
                    f"No A* path from here to node {self._nav_goal_idx + 1} - stopped."
                )
                return
            self._nav_wait_until = now + 0.25
            self._nav_set_status(
                f"Reached node {self._nav_goal_idx}/{len(nodes_world)}. "
                f"Next: node {self._nav_goal_idx + 1} "
                f"({path_length(leg):.2f} m leg)...",
                ACCENT,
            )
            self._redraw_nav()
            return

        if now < self._nav_wait_until:
            return
        if now < self._nav_cmd_until:
            # A move:done reply from the robot can finish a step early.
            if not (self._move_done_ts > self._nav_cmd_sent
                    and now - self._nav_cmd_sent > 0.08):
                return

        if not self._nav_path:
            leg = self._nav_plan_leg(pose)
            if leg is None:
                self.stop_navigation(
                    f"No A* path to node {self._nav_goal_idx + 1} - stopped."
                )
                return

        target = pick_lookahead(self._nav_path, (x, y), lookahead=0.35)
        heading_err = wrap_angle(
            math.atan2(target[1] - y, target[0] - x) - th
        )
        err_deg = math.degrees(heading_err)

        if abs(err_deg) > 10.0:
            deg = max(-12.0, min(12.0, err_deg))
            if abs(deg) < 4.0:
                deg = math.copysign(4.0, deg)
            cmd_ang = -round(deg) if self.invert_turn else round(deg)
            if cmd_ang == 0:
                cmd_ang = 1 if deg > 0 else -1
            self._nav_send(f"move[0,{cmd_ang}]")
            self._nav_cmd_sent = now
            self._nav_cmd_until = now + abs(cmd_ang) / 40.0 + 0.20
            self._nav_set_status(
                f"Node {self._nav_goal_idx + 1}/{len(nodes_world)}  "
                f"turning {'left' if cmd_ang > 0 else 'right'} {abs(cmd_ang)} deg  "
                f"(heading err {err_deg:+.0f} deg, dist {dist_node:.2f} m)",
                INFO,
            )
            return

        # Aligned: take a short forward step (re-check lidar first).
        if self.lidar_enabled and self.lidar_distance is not None:
            if self.lidar_distance < self.obstacle_distance:
                self._nav_handle_obstacle(pose)
                return
        target_dist = math.hypot(target[0] - x, target[1] - y)
        step_mm = int(max(40, min(120, round(target_dist * 1000 / 20.0) * 20)))
        self._nav_send(f"move[{step_mm},0]")
        self._nav_cmd_sent = now
        self._nav_cmd_until = now + (step_mm / 1000.0) / 0.3 + 0.20
        self._nav_set_status(
            f"Node {self._nav_goal_idx + 1}/{len(nodes_world)}  "
            f"forward {step_mm} mm  (heading err {err_deg:+.0f} deg, "
            f"dist {dist_node:.2f} m)",
            ACCENT,
        )

    def _nav_handle_obstacle(self, pose: tuple[float, float, float]) -> None:
        self._nav_send_stop()
        x, y, th = pose
        d = self.lidar_distance if self.lidar_distance is not None else self.obstacle_distance
        d = max(0.15, min(float(d), 2.0))
        ox = x + math.cos(th) * d
        oy = y + math.sin(th) * d
        # Do not record the same obstacle twice (repeated detections at nearly
        # the same spot still count towards the replan limit below).
        if not any(math.hypot(ox - px, oy - py) < 0.25
                   for px, py in self._nav_temp_obs):
            self._nav_temp_obs.append((ox, oy))
        self._nav_replans += 1
        if self._nav_replans > 8:
            self.stop_navigation(
                f"Obstacle ahead at {d:.2f} m - too many replans, stopped."
            )
            return
        nodes_world = self._nav_nodes_world()
        if self._nav_goal_idx >= len(nodes_world):
            return
        extra = self._nav_extra_mask()
        path = self._nav_map.plan(
            (x, y), nodes_world[self._nav_goal_idx],
            self.nav_robot_radius, extra,
        )
        if path is None:
            self.stop_navigation(
                f"Obstacle ahead at {d:.2f} m - no alternate path, stopped."
            )
            return
        self._nav_path = path
        self._nav_cmd_until = 0.0
        self._nav_wait_until = time.time() + 0.35
        self._nav_last_pose_change_ts = time.time()
        self._nav_set_status(
            f"OBSTACLE AHEAD at {d:.2f} m - stopped and replanned A* around it "
            f"(attempt {self._nav_replans}, {path_length(path):.2f} m leg).",
            WARN,
        )
        self._redraw_nav()

    def _nav_finish(self, msg: str) -> None:
        self._nav_running = False
        if self._nav_job is not None:
            try:
                self.root.after_cancel(self._nav_job)
            except Exception:
                pass
            self._nav_job = None
        self._nav_send_stop()
        self._nav_cmd_until = 0.0
        try:
            if self._nav_start_btn is not None:
                self._nav_start_btn.config(state="normal", bg="#16a34a", fg="white")
        except tk.TclError:
            pass
        self._nav_set_status(msg, ACCENT)
        self._redraw_nav()

    def stop_navigation(self, msg: str = "Navigation stopped.") -> None:
        was_running = self._nav_running
        self._nav_running = False
        if self._nav_job is not None:
            try:
                self.root.after_cancel(self._nav_job)
            except Exception:
                pass
            self._nav_job = None
        self.pressed.clear()
        if was_running or self.last_move_cmd != "move[0,0]":
            try:
                self.link.send("move[0,0]")
            except Exception:
                pass
        self.last_move_cmd = "move[0,0]"
        self._nav_cmd_until = 0.0
        self._nav_wait_until = 0.0
        self._refresh_visuals("move[0,0]")
        try:
            if self._nav_start_btn is not None:
                self._nav_start_btn.config(state="normal", bg="#16a34a", fg="white")
        except tk.TclError:
            pass
        if self._nav_status_var is not None:
            self._nav_set_status(msg, WARN if was_running else MUTED)
        self._redraw_nav()

    # ---- navigation drawing ---- #
    def _nav_periodic(self) -> None:
        if self._nav_win is None:
            return
        try:
            if not self._nav_win.winfo_exists():
                self._nav_win = None
                return
        except tk.TclError:
            self._nav_win = None
            return
        self._update_nav_pose_label()
        self._redraw_nav()
        self._nav_periodic_job = self.root.after(500, self._nav_periodic)

    def _update_nav_pose_label(self) -> None:
        if self._nav_pose_var is None:
            return
        pose = self._nav_get_pose()
        if pose is None:
            self._nav_pose_var.set("pose: -- (no serial/HTTP pose yet)")
        else:
            x, y, th = pose
            extra = ""
            if self._nav_map is not None and self._nav_map.calibrated:
                try:
                    px, py = self._nav_map.world_to_pixel(x, y)
                    extra = f"   pixel=({px:.1f},{py:.1f})"
                except Exception:
                    pass
            self._nav_pose_var.set(
                f"pose: x={x:.2f}  y={y:.2f}  heading={math.degrees(th):.1f} deg{extra}"
            )

    def _redraw_nav(self) -> None:
        canvas = self._nav_canvas
        map_ = self._nav_map
        if canvas is None or map_ is None:
            return
        try:
            if not canvas.winfo_exists():
                return
        except tk.TclError:
            return
        z = self._nav_zoom
        w, h = map_.w, map_.h
        key = (self._nav_map_path, z)
        if self._nav_photo is None or self._nav_photo_key != key:
            try:
                resized = map_.image.resize((max(1, w * z), max(1, h * z)),
                                           Image.NEAREST)
                self._nav_photo = ImageTk.PhotoImage(resized)
                self._nav_photo_key = key
            except Exception as exc:
                self._nav_set_status(f"Cannot render map image: {exc}", DANGER)
                return
        try:
            canvas.delete("all")
            canvas.create_image(8, 8, anchor="nw", image=self._nav_photo)

            def to_canvas(px: float, py: float) -> tuple[float, float]:
                return 8.0 + px * z, 8.0 + py * z

            # Live laser scan overlay (calibration check)
            if self._nav_laser_pts and map_.calibrated:
                pose = self._nav_get_pose()
                for lx, ly in self._nav_laser_pts:
                    px, py = map_.world_to_pixel(lx, ly)
                    if 0 <= px < w and 0 <= py < h:
                        X, Y = to_canvas(px, py)
                        color = "#38bdf8"
                        rad = 2
                        if pose is not None:
                            d = math.hypot(lx - pose[0], ly - pose[1])
                            if d < self.obstacle_distance:
                                color, rad = "#ef4444", 3
                        canvas.create_oval(X - rad, Y - rad, X + rad, Y + rad,
                                           fill=color, outline=color)

            # Temporary obstacles recorded during navigation
            if self._nav_temp_obs and map_.calibrated:
                for ox, oy in self._nav_temp_obs:
                    px, py = map_.world_to_pixel(ox, oy)
                    X, Y = to_canvas(px, py)
                    r = max(9, int((self.nav_robot_radius + 0.15)
                                   / map_.resolution * z))
                    canvas.create_oval(X - r, Y - r, X + r, Y + r,
                                       outline="#f97316", width=2)

            # A* path
            if self._nav_path and map_.calibrated:
                coords = []
                for wx, wy in self._nav_path:
                    px, py = map_.world_to_pixel(wx, wy)
                    X, Y = to_canvas(px, py)
                    coords.extend((X, Y))
                if len(coords) >= 4:
                    canvas.create_line(*coords, fill="#facc15", width=3,
                                       capstyle="round", joinstyle="round")

            # Waypoint nodes
            for i, (nx, ny) in enumerate(self._nav_nodes):
                X, Y = to_canvas(nx, ny)
                active = self._nav_running and i == self._nav_goal_idx
                outline = "#bef264" if active else "#ffffff"
                canvas.create_oval(X - 10, Y - 10, X + 10, Y + 10,
                                   fill="#f97316", outline=outline, width=3)
                canvas.create_text(X, Y, text=str(i + 1), fill="#111827",
                                   font=("Segoe UI", 9, "bold"))

            # Robot marker (triangle pointing along heading)
            pose = self._nav_get_pose()
            if pose is not None and map_.calibrated:
                px, py = map_.world_to_pixel(pose[0], pose[1])
                X, Y = to_canvas(px, py)
                th = pose[2]
                dx, dy = math.cos(th), -math.sin(th)  # pixel-space direction
                qx, qy = -dy, dx
                tip = (X + 15 * dx, Y + 15 * dy)
                left = (X - 9 * dx + 7 * qx, Y - 9 * dy + 7 * qy)
                right = (X - 9 * dx - 7 * qx, Y - 9 * dy - 7 * qy)
                canvas.create_polygon(
                    tip[0], tip[1], left[0], left[1], right[0], right[1],
                    fill="#22c55e", outline="#052e16", width=2,
                )
                canvas.create_oval(X - 2, Y - 2, X + 2, Y + 2,
                                   fill="#052e16", outline="")

            canvas.config(scrollregion=(0, 0, w * z + 16, h * z + 16))
        except tk.TclError:
            pass

    def _update_mode_ui(self, n: int) -> None:
        self.robot_mode = n
        name = _MODES.get(n, "unknown")
        self.info_mode.set(f"{name} (model:{n})")
        if n == 2:
            self._mapping_pending = False
            self._saving_map = False
            self.map_btn.config(state="disabled", bg=TILE, fg=MUTED)
            self.save_btn.config(state="normal", bg="#16a34a", fg="white")
            self.map_status_var.set(
                "Mapping mode active: drive around to map the area, then click SAVE MAP."
            )
            self.map_status_label.config(fg=ACCENT)
        elif n == 1:
            saved = self._saving_map
            self._saving_map = False
            self._mapping_pending = False
            self.map_btn.config(state="normal", bg="#2563eb", fg="white")
            self.save_btn.config(state="disabled", bg=TILE, fg=MUTED)
            if saved:
                self.map_status_var.set("Map saved. Robot is back in navigation mode.")
                self.map_status_label.config(fg=ACCENT)
                self.root.after(150, self.view_map)
            else:
                self.map_status_var.set(
                    "Navigation mode. Click START MAPPING to map the area."
                )
                self.map_status_label.config(fg=MUTED)
        else:
            self.map_status_var.set(f"Robot mode: {name} (model:{n})")
            self.map_status_label.config(fg=INFO)

    def _refresh_visuals(self, cmd: str) -> None:
        moving = cmd != "move[0,0]"
        active = "#22c55e"
        idle = TILE

        self.up_tile.config(bg=(active if "Up" in self.pressed else idle),
                            fg=("#052e16" if "Up" in self.pressed else TEXT))
        self.down_tile.config(bg=(active if "Down" in self.pressed else idle),
                              fg=("#052e16" if "Down" in self.pressed else TEXT))
        self.left_tile.config(bg=(INFO if "Left" in self.pressed else idle),
                              fg=("#082f49" if "Left" in self.pressed else TEXT))
        self.right_tile.config(bg=(INFO if "Right" in self.pressed else idle),
                               fg=("#082f49" if "Right" in self.pressed else TEXT))

        if self.obstacle_blocked and not moving:
            state, state_fg = "BLOCKED", DANGER
        elif moving:
            state, state_fg = "MOVING", ACCENT
        else:
            state, state_fg = "IDLE", MUTED
        self.state_tile.config(text=state, fg=state_fg)
        if moving:
            self.cmd_label.config(
                text=f"command: {cmd}  ({self.rate_hz:g} Hz continuous)", fg=ACCENT
            )
        elif self.obstacle_blocked:
            self.cmd_label.config(
                text=f"command: move[0,0]  (obstacle < {self.obstacle_distance:.2f} m)",
                fg=DANGER,
            )
        else:
            self.cmd_label.config(text="command: move[0,0] (idle)", fg=INFO)

    # ------------------------------------------------------------------ #
    # Telemetry polling
    # ------------------------------------------------------------------ #
    def _poll(self) -> None:
        try:
            while True:
                kind, text = self.link.queue.get_nowait()
                if kind == "error":
                    self.conn_label.config(text=f"DISCONNECTED: {text}", fg=DANGER)
                    continue
                if kind == "map_ok":
                    self._on_map_loaded(text)
                    continue
                if kind == "map_err":
                    self._on_map_error(text)
                    continue
                if kind == "lidar_live":
                    self._on_lidar_live(text)
                    continue
                if kind == "lidar_live_err":
                    if self._lidar_win is not None:
                        self._set_live_lidar_status(
                            f"Live lidar error from http://{self.robot_host}: {text}", WARN
                        )
                    continue
                if kind == "nav_pose":
                    self._http_pose = text
                    continue
                if kind == "nav_current_map":
                    self._on_current_map_info(text)
                    continue
                if kind == "nav_calib":
                    self._on_nav_calib_result(text)
                    continue
                self._handle_frame(text)
        except queue.Empty:
            pass
        if self.lidar_distance is not None:
            stale = time.time() - self.lidar_last_time > self.lidar_stale_s
            if stale != self._lidar_stale_flag:
                self._lidar_stale_flag = stale
                self._update_lidar_ui()
        self._poll_job = self.root.after(50, self._poll)

    def _handle_frame(self, text: str) -> None:
        m = _POSE_RE.match(text)
        if m:
            x, y, heading = (float(g) for g in m.groups())
            self.serial_pose = (x, y, heading)
            self.serial_pose_time = time.time()
            self.pose_x.set(f"{x:.2f}")
            self.pose_y.set(f"{y:.2f}")
            self.pose_h.set(f"{heading:.2f}")
            self.pose_deg.set(
                f"orientation {heading * 180.0 / 3.141592653589793:.1f} deg"
            )
            return
        if text.startswith("move:done"):
            self._move_done_ts = time.time()
            return
        if text.startswith("sys:boot:"):
            self.info_host.set(text[len("sys:boot:"):])
            return
        ml = _LASER_RE.match(text)
        if ml:
            try:
                self.lidar_distance = float(ml.group(1))
            except ValueError:
                return
            self.lidar_last_time = time.time()
            self._lidar_stale_flag = False
            blocked = self._obstacle_in_front()
            if blocked:
                # Cut forward motion now; reversing and turning stay available.
                lin, ang = self._target_velocity()
                if lin > 0:
                    self.obstacle_blocked = True
                    self._apply_motion()
            else:
                was_blocked = self.obstacle_blocked
                self.obstacle_blocked = False
                if was_blocked and self.pressed:
                    lin, ang = self._target_velocity()
                    if lin > 0:
                        self._apply_motion()  # obstacle cleared: resume immediately
            self._update_lidar_ui()
            if self.pressed:
                self._refresh_visuals(self.last_move_cmd)
            return
        mm = _MODEL_RE.match(text)
        if mm:
            self._update_mode_ui(int(mm.group(1)))
            return
        mi = _IP_RE.match(text)
        if mi:
            self.info_ip.set(f"{mi.group(1)} @ {mi.group(2)}")
            ip = mi.group(2).strip()
            if (not self._host_locked
                    and re.match(r"^\d{1,3}(?:\.\d{1,3}){3}$", ip)
                    and not ip.startswith("127.")):
                self.robot_host = ip
            return
        if text.startswith("current_map["):
            return
        if text.startswith("battery_info{"):
            self.tel_battery.set(decode_payload(text)["display"])
            return
        if text.startswith("wheel_status{"):
            self.tel_wheel.set(decode_payload(text)["display"])
            return
        if text.startswith("current_info{"):
            self.tel_current.set(decode_payload(text)["display"])
            return
        if text.startswith("check_sensors{"):
            self.tel_sensors.set(decode_payload(text)["display"])
            return
        if text.startswith("core_data{"):
            self.tel_core.set(decode_payload(text)["display"])
            return
        if text.startswith("fitness_score:"):
            self.tel_fitness.set(text.split(":", 1)[1])
            return
        if text.startswith("base_data"):
            return
        if text.startswith("hfls_version"):
            return
        # Anything unexpected: show it in the small status line.
        self.info_reply.set(f"reply: {text[:60]}")

    def _heartbeat(self) -> None:
        if not self.dry_run:
            self.link.send("keep_connect")
        self._heartbeat_job = self.root.after(5000, self._heartbeat)

    # ------------------------------------------------------------------ #
    # Lifecycle
    # ------------------------------------------------------------------ #
    def on_close(self) -> None:
        try:
            if self._nav_running:
                self.stop_navigation("Window closed - navigation stopped")
            if self._nav_http_stop_evt is not None:
                self._nav_http_stop_evt.set()
            for job in (self._nav_job, self._nav_periodic_job):
                if job is not None:
                    try:
                        self.root.after_cancel(job)
                    except Exception:
                        pass
            self._lidar_polling = False
            if self._lidar_stop_evt is not None:
                self._lidar_stop_evt.set()
            self.pressed.clear()
            try:
                self._send_stop()
            except Exception:
                pass
            if not self.dry_run:
                try:
                    if self.lidar_enabled:
                        self.link.send("switch_lidar[off]")
                except Exception:
                    pass
                try:
                    self.link.send("nav:get_pose[off]")
                except Exception:
                    pass
        finally:
            try:
                self.root.after_cancel(self._poll_job)
            except Exception:
                pass
            try:
                self.root.after_cancel(self._heartbeat_job)
            except Exception:
                pass
            try:
                self.root.after_cancel(self._motion_job)
            except Exception:
                pass
            self.link.close()
            try:
                self.root.destroy()
            except tk.TclError:
                pass

    def run(self) -> None:
        self.root.mainloop()


def main() -> int:
    ap = argparse.ArgumentParser(description="REEMAN arrow-key desktop remote controller")
    ap.add_argument("--port", help="serial port (default: auto-detect, falls back to COM16)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=int, default=35, help="initial drive/turn speed 1-100 (default 35)")
    ap.add_argument("--rate", type=float, default=10.0,
                    help="continuous command rate in Hz while a key is held (default 10)")
    ap.add_argument("--obstacle-distance", type=float, default=0.8,
                    help="stop forward motion when lidar front distance is below this many meters (default 0.8)")
    ap.add_argument("--no-lidar", action="store_true",
                    help="do not enable the lidar obstacle-stop report")
    ap.add_argument("--host", default=None,
                    help="robot IP for the map web API (default: 10.7.101.254 or IP from ip:request)")
    ap.add_argument("--robot-radius", type=float, default=0.25,
                    help="robot clearance radius in meters for A* navigation planning (default 0.25)")
    ap.add_argument("--dry-run", action="store_true",
                    help="run UI without opening the serial port (no robot movement)")
    args = ap.parse_args()

    try:
        app = RemoteApp(port=args.port, baud=args.baud, speed=args.speed,
                        rate_hz=args.rate, obstacle_distance=args.obstacle_distance,
                        no_lidar=args.no_lidar, robot_host=args.host,
                        robot_radius=args.robot_radius, dry_run=args.dry_run)
    except Exception as exc:
        print(f"Could not open serial port: {exc}", file=sys.stderr)
        return 1
    app.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
