#!/usr/bin/env python3
"""REEMAN arrow-key desktop remote controller (tkinter GUI).

Controls:
    Up / Down      drive forward / backward while held (continuous stream)
    Left / Right   turn left / right while held
    combinations   e.g. Up + Left drives forward while turning (diagonal)
    Space          emergency stop (also a big STOP button)
    + / -          adjust drive/turn speed (1-100, default 35)
    T              invert left/right turn direction (if reversed)
    Esc            stop and quit

Each move[...] command from the robot is only a single timed motion step, so the
controller re-sends the current velocity command continuously at --rate Hz (10 Hz
by default) while any arrow key is held, and sends move[0,0] when stopped.

The serial protocol's move[distance,angle] only accepts straight motion OR
rotation (one of distance/angle must be 0 - the robot cannot walk a true arc),
so a combined diagonal (Up/Down + Left/Right) is emitted as strictly alternating
move[linear,0] and move[0,angular] frames, sent at twice --rate (one frame every
half period) so the robot advances and turns together in a staircase arc.

Motion is immediate (no ramp): pressing a key jumps straight to the target speed
and releasing it sends move[0,0] instantly.

Lidar obstacle stop: the app turns on the lidar distance report
(switch_lidar[on]) and reads laser[<meters>] frames. While the measured front
distance is below --obstacle-distance (default 0.8 m), straight-ahead forward
motion is blocked, the stop command is streamed continuously while the key stays
held, and a red OBSTACLE AHEAD banner is shown at the top. Reversing, turning in
place, and diagonal forward+turn (interleaved forward/turn frames) remain
available so you can steer away. Lidar is switched off again on exit.

Mapping: the "Start Mapping" button sends model:mapping (robot enters mapping
mode, model:2). Drive around with the arrow keys to map the area, then click
"Save Map" which stops the robot, sends save_map, and returns to navigation mode
(model:1). "View Map" fetches the current map image from the robot's HTTP API
(GET /reeman/current_map + POST /download/export_map) and opens it in a zoomable
viewer; the PNG is also saved under ./maps/. The viewer opens automatically after
a map is saved. "Live Lidar" opens a real-time robot-centred lidar plot that polls
/reeman/laser and /reeman/pose about 5 times per second, showing range rings,
obstacle-threshold colouring and the nearest/front distance.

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
        dry_run: bool = False,
    ):
        self.dry_run = dry_run
        self.speed = max(1, min(100, int(speed)))
        self.rate_hz = max(1.0, min(50.0, float(rate_hz)))
        self._send_period = 1.0 / self.rate_hz
        self._last_motion_send = 0.0
        self._motion_job = None
        self._diag_flip = False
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
        self._live_lidar_status = None
        self._live_lidar_status_label = None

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
        return linear, angular

    def _obstacle_in_front(self) -> bool:
        """True when fresh lidar data says something is closer than the threshold."""
        if not self.lidar_enabled or self.lidar_distance is None:
            return False
        if time.time() - self.lidar_last_time > self.lidar_stale_s:
            return False
        return self.lidar_distance < self.obstacle_distance

    def _is_diagonal(self) -> bool:
        linear, angular = self._target_velocity()
        return linear != 0 and angular != 0

    def _effective_period(self) -> float:
        # Diagonal interleaves forward/turn frames at twice the stream rate.
        return self._send_period / 2.0 if self._is_diagonal() else self._send_period

    def _compute_command(self) -> str:
        """Instant command for the currently held keys (with obstacle block).

        The robot's serial move[distance,angle] protocol only accepts straight
        motion OR rotation (one of the two must be 0), so a combined forward+turn
        is emitted as alternating move[linear,0] and move[0,angular] frames.
        """
        linear, angular = self._target_velocity()
        # Only block straight-ahead forward; with a turn key held the user is
        # steering (diagonal / arc), so leave the combined command intact.
        if linear > 0 and angular == 0 and self._obstacle_in_front():
            linear = 0
            if not self.obstacle_blocked:
                self.obstacle_blocked = True
                self._update_lidar_ui(force_stop=True)
        else:
            self.obstacle_blocked = False
        if linear != 0 and angular != 0:
            if self._diag_flip:
                return f"move[0,{angular}]"
            return f"move[{linear},0]"
        return f"move[{linear},{angular}]"

    def _apply_motion(self) -> None:
        """Send the velocity immediately (key change / speed change / turn flip)."""
        cmd = self._compute_command()
        if cmd == "move[0,0]":
            self._send_stop()
        else:
            self.link.send(cmd)
            if self._is_diagonal():
                self._diag_flip = not self._diag_flip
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
                if now - self._last_motion_send >= self._effective_period():
                    self.link.send(cmd)
                    if self._is_diagonal():
                        self._diag_flip = not self._diag_flip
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
            tgt_lin, tgt_ang = self._target_velocity()
            if tgt_lin != 0 and tgt_ang != 0:
                text = (
                    f"command: diagonal (alternating move[{tgt_lin},0] / "
                    f"move[0,{tgt_ang}])  ({self.rate_hz:g} Hz interleaved)"
                )
            else:
                text = f"command: {cmd}  ({self.rate_hz:g} Hz continuous)"
            self.cmd_label.config(text=text, fg=ACCENT)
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
            self.pose_x.set(f"{x:.2f}")
            self.pose_y.set(f"{y:.2f}")
            self.pose_h.set(f"{heading:.2f}")
            self.pose_deg.set(
                f"orientation {heading * 180.0 / 3.141592653589793:.1f} deg"
            )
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
                # Cut straight-ahead forward motion now; diagonal (turning while
                # moving forward) stays available so you can steer away.
                lin, ang = self._target_velocity()
                if lin > 0 and ang == 0:
                    self.obstacle_blocked = True
                    self._apply_motion()
                elif self.obstacle_blocked and ang != 0:
                    self.obstacle_blocked = False
                    if self.pressed:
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
    ap.add_argument("--dry-run", action="store_true",
                    help="run UI without opening the serial port (no robot movement)")
    args = ap.parse_args()

    try:
        app = RemoteApp(port=args.port, baud=args.baud, speed=args.speed,
                        rate_hz=args.rate, obstacle_distance=args.obstacle_distance,
                        no_lidar=args.no_lidar, robot_host=args.host,
                        dry_run=args.dry_run)
    except Exception as exc:
        print(f"Could not open serial port: {exc}", file=sys.stderr)
        return 1
    app.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
