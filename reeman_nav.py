#!/usr/bin/env python3
"""Map-based A* navigation helpers for the REEMAN remote controller.

A saved map PNG (exported from the robot) is treated as an occupancy grid:
  * bright pixels (grey > 200)  -> free space
  * dark pixels (walls/edges)   -> obstacles
  * teal / unknown / everything else -> blocked (we do not path through unknown)

Pixel coordinates are converted to the robot's map/world frame (metres) using
a per-map calibration stored next to the PNG as ``<map>.calib.json``:

    px = (world_x - origin_x) / resolution
    py = (origin_y - world_y) / resolution      (image row 0 = top = max y)

The calibration can be entered manually or fitted automatically from the
robot's live pose + laser scan (``NavMap.calibrate``) by lining the scan points
up with the dark wall pixels of the map.
"""

from __future__ import annotations

import heapq
import json
import math
import os
from typing import Optional

import numpy as np
from PIL import Image

FREE_THRESHOLD = 200.0
DARK_THRESHOLD = 110.0
TEAL_RGB = np.array([135.0, 204.0, 207.0], dtype=np.float32)
INF = float("inf")


def wrap_angle(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class NavMap:
    """A saved map PNG with occupancy grid, calibration and A* planner."""

    def __init__(self, path: str):
        self.path = path
        self.name = os.path.splitext(os.path.basename(path))[0]
        self.image = Image.open(path).convert("RGB")
        rgb = np.asarray(self.image, dtype=np.float32)
        self.rgb = rgb.astype(np.uint8)
        self.gray = rgb.mean(axis=2)
        self.free = self.gray > FREE_THRESHOLD
        # Everything that is not clearly free (walls, anti-aliased edges, teal
        # unknown area) is treated as blocked for planning.
        self.obstacle = ~self.free
        # Split non-free pixels into unexplored/unknown (teal) and walls/edges
        # so the studio can find exploration frontiers and report coverage.
        color_dist = np.linalg.norm(rgb - TEAL_RGB, axis=2)
        self.unknown = (~self.free) & (color_dist < 60.0)
        self.wall = (~self.free) & ~self.unknown
        self.h, self.w = self.free.shape

        self.resolution: Optional[float] = None
        self.origin_x: Optional[float] = None
        self.origin_y: Optional[float] = None  # world y at image row 0 (top)
        self._inflated_cache: dict[int, np.ndarray] = {}
        self._free_interior_cache: Optional[np.ndarray] = None
        self._calib_path = os.path.splitext(path)[0] + ".calib.json"
        self.load_calibration()

    # ------------------------------------------------------------------ #
    # Calibration
    # ------------------------------------------------------------------ #
    @property
    def calibrated(self) -> bool:
        return (
            self.resolution is not None
            and self.resolution > 0
            and self.origin_x is not None
            and self.origin_y is not None
        )

    def load_calibration(self) -> bool:
        try:
            with open(self._calib_path, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            res = float(data["resolution"])
            ox = float(data["origin_x"])
            oy = float(data["origin_y"])
            if res > 0:
                self.resolution, self.origin_x, self.origin_y = res, ox, oy
                return True
        except Exception:
            pass
        return False

    def set_calibration(self, resolution: float, origin_x: float,
                        origin_y: float, save: bool = True) -> None:
        if resolution <= 0:
            raise ValueError("resolution must be > 0")
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        if save:
            self.save_calibration()

    def save_calibration(self) -> None:
        if not self.calibrated:
            return
        data = {
            "resolution": self.resolution,
            "origin_x": self.origin_x,
            "origin_y": self.origin_y,
            "map": os.path.basename(self.path),
        }
        try:
            with open(self._calib_path, "w", encoding="utf-8") as fh:
                json.dump(data, fh, indent=2)
        except OSError:
            pass

    def world_to_pixel(self, x: float, y: float) -> tuple[float, float]:
        """World metres -> floating pixel (px=column, py=row)."""
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        px = (x - self.origin_x) / self.resolution
        py = (self.origin_y - y) / self.resolution
        return px, py

    def pixel_to_world(self, px: float, py: float) -> tuple[float, float]:
        """Pixel (column, row) -> world metres."""
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        x = self.origin_x + px * self.resolution
        y = self.origin_y - py * self.resolution
        return x, y

    def world_span(self) -> tuple[float, float, float, float]:
        """Return (min_x, max_x, min_y, max_y) covered by the image."""
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        min_x = self.origin_x
        max_x = self.origin_x + self.w * self.resolution
        max_y = self.origin_y
        min_y = self.origin_y - self.h * self.resolution
        return min_x, max_x, min_y, max_y

    # ------------------------------------------------------------------ #
    # Grid preparation
    # ------------------------------------------------------------------ #
    def inflate(self, radius_m: float) -> np.ndarray:
        """Return blocked grid with obstacles dilated by radius_m."""
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        r_px = max(0, int(math.ceil(radius_m / self.resolution)))
        if r_px in self._inflated_cache:
            return self._inflated_cache[r_px]
        blocked = self.obstacle.copy()
        if r_px > 0:
            out = blocked.copy()
            h, w = blocked.shape
            for dy in range(-r_px, r_px + 1):
                for dx in range(-r_px, r_px + 1):
                    if dx * dx + dy * dy > r_px * r_px:
                        continue
                    if dx == 0 and dy == 0:
                        continue
                    # out[y, x] |= blocked[y - dy, x - dx]
                    ys0 = max(0, dy)
                    ys1 = min(h, h + dy)
                    xs0 = max(0, dx)
                    xs1 = min(w, w + dx)
                    out[ys0:ys1, xs0:xs1] |= blocked[ys0 - dy:ys1 - dy,
                                                    xs0 - dx:xs1 - dx]
            blocked = out
        # Border is always blocked so paths cannot run off the image.
        blocked[0, :] = True
        blocked[-1, :] = True
        blocked[:, 0] = True
        blocked[:, -1] = True
        self._inflated_cache[r_px] = blocked
        return blocked

    def extra_obstacle_mask(self, points_world, radius_m: float,
                            base_shape: Optional[tuple[int, int]] = None
                            ) -> Optional[np.ndarray]:
        """Build a bool mask marking discs around given world points."""
        if not points_world or not self.calibrated:
            return None
        h, w = base_shape if base_shape is not None else (self.h, self.w)
        r_px = max(1, int(math.ceil(radius_m / self.resolution)))
        mask = np.zeros((h, w), dtype=bool)
        yy, xx = np.ogrid[-r_px:r_px + 1, -r_px:r_px + 1]
        disc = (xx * xx + yy * yy) <= r_px * r_px
        for ox, oy in points_world:
            px, py = self.world_to_pixel(ox, oy)
            c, r = int(round(px)), int(round(py))
            c0, c1 = max(0, c - r_px), min(w, c + r_px + 1)
            r0, r1 = max(0, r - r_px), min(h, r + r_px + 1)
            if c0 >= c1 or r0 >= r1:
                continue
            sub = disc[r0 - (r - r_px):r1 - (r - r_px),
                       c0 - (c - r_px):c1 - (c - r_px)]
            mask[r0:r1, c0:c1] |= sub
        return mask

    def unmapped_scan_points(self, points_world, near_xy=None,
                             max_range: float = 3.5
                             ) -> list[tuple[float, float]]:
        """Return live scan points that look like obstacles inside free space.

        Returns scan points that fall inside the interior of the mapped free
        area. Points on or immediately next to mapped walls / unknown borders
        are ignored because those are already represented by the occupancy
        grid. This lets the planner bend around obstacles that are currently
        seen by LiDAR even before they have been added to the saved map.
        """
        if not self.calibrated or points_world is None:
            return []
        try:
            pts = np.asarray(points_world, dtype=np.float64)
        except Exception:
            return []
        if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
            return []
        pts = pts[:, :2]
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) == 0:
            return []
        if near_xy is not None:
            nx, ny = float(near_xy[0]), float(near_xy[1])
            dist = np.hypot(pts[:, 0] - nx, pts[:, 1] - ny)
            pts = pts[dist <= float(max_range)]
            if len(pts) == 0:
                return []
        cols = np.rint((pts[:, 0] - self.origin_x) / self.resolution).astype(int)
        rows = np.rint((self.origin_y - pts[:, 1]) / self.resolution).astype(int)
        valid = ((cols >= 0) & (cols < self.w)
                 & (rows >= 0) & (rows < self.h))
        if not valid.any():
            return []
        pts = pts[valid]
        cols = cols[valid]
        rows = rows[valid]
        if self._free_interior_cache is None:
            self._free_interior_cache = _erode(self.free)
        interior = self._free_interior_cache[rows, cols]
        pts = pts[interior]
        cols = cols[interior]
        rows = rows[interior]
        if len(pts) == 0:
            return []
        # Keep one point per map cell to avoid dense duplicate discs.
        seen: set[tuple[int, int]] = set()
        out: list[tuple[float, float]] = []
        for p, c, r in zip(pts, cols, rows):
            key = (int(c), int(r))
            if key in seen:
                continue
            seen.add(key)
            out.append((float(p[0]), float(p[1])))
        return out

    # ------------------------------------------------------------------ #
    # A* path planning
    # ------------------------------------------------------------------ #
    @staticmethod
    def _nearest_free(blocked: np.ndarray, c: int, r: int,
                      max_radius: int = 40) -> Optional[tuple[int, int]]:
        h, w = blocked.shape
        c = max(0, min(w - 1, c))
        r = max(0, min(h - 1, r))
        if not blocked[r, c]:
            return c, r
        # Spiral / BFS ring search for the closest free cell.
        best = None
        best_d2 = INF
        for rad in range(1, max_radius + 1):
            for dr in range(-rad, rad + 1):
                for dc in (-rad, rad) if abs(dr) != rad else range(-rad, rad + 1):
                    rr, cc = r + dr, c + dc
                    if 0 <= rr < h and 0 <= cc < w and not blocked[rr, cc]:
                        d2 = dr * dr + dc * dc
                        if d2 < best_d2:
                            best_d2, best = d2, (cc, rr)
            if best is not None and best_d2 <= rad * rad:
                return best
        return best

    def _line_clear(self, blocked: np.ndarray, c0: float, r0: float,
                    c1: float, r1: float) -> bool:
        h, w = blocked.shape
        dist = math.hypot(c1 - c0, r1 - r0)
        n = max(1, int(math.ceil(dist * 2.0)))
        for i in range(n + 1):
            t = i / n
            c = int(round(c0 + (c1 - c0) * t))
            r = int(round(r0 + (r1 - r0) * t))
            if c < 0 or c >= w or r < 0 or r >= h or blocked[r, c]:
                return False
        return True

    def _smooth_cells(self, blocked: np.ndarray,
                      cells: list[tuple[int, int]]) -> list[tuple[int, int]]:
        if len(cells) <= 2:
            return cells
        out = [cells[0]]
        i = 0
        n = len(cells)
        while i < n - 1:
            j = n - 1
            while j > i + 1:
                if self._line_clear(blocked, cells[i][0], cells[i][1],
                                    cells[j][0], cells[j][1]):
                    break
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def plan(self, start_xy: tuple[float, float],
             goal_xy: tuple[float, float],
             radius_m: float = 0.25,
             extra_mask: Optional[np.ndarray] = None
             ) -> Optional[list[tuple[float, float]]]:
        """A* path from start to goal in world coordinates.

        Returns a list of world waypoints (start -> ... -> goal), or None if
        no path exists. ``radius_m`` inflates walls/obstacles for robot size.
        """
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        blocked = self.inflate(radius_m).copy()
        if extra_mask is not None and extra_mask.shape == blocked.shape:
            blocked |= extra_mask
        h, w = blocked.shape

        spx, spy = self.world_to_pixel(*start_xy)
        gpx, gpy = self.world_to_pixel(*goal_xy)
        s_px, s_py = int(round(spx)), int(round(spy))
        g_px, g_py = int(round(gpx)), int(round(gpy))
        start_free = (0 <= s_px < w and 0 <= s_py < h
                      and not blocked[s_py, s_px])
        goal_free = (0 <= g_px < w and 0 <= g_py < h
                     and not blocked[g_py, g_px])
        s_near = self._nearest_free(blocked, s_px, s_py)
        g_near = self._nearest_free(blocked, g_px, g_py)
        if s_near is None or g_near is None:
            return None
        sc, sr = s_near
        gc, gr = g_near
        start = (sc, sr)
        goal = (gc, gr)
        start_pt = (start_xy if start_free else
                    self.pixel_to_world(sc, sr))
        goal_pt = (goal_xy if goal_free else
                   self.pixel_to_world(gc, gr))
        if start == goal:
            return [start_pt, goal_pt] if start_pt != goal_pt else [start_pt]

        # A* on 8-connected grid (octile heuristic)
        n_cells = h * w
        start_i = sr * w + sc
        goal_i = gr * w + gc
        g_score = np.full(n_cells, INF, dtype=np.float64)
        parent = np.full(n_cells, -1, dtype=np.int32)
        g_score[start_i] = 0.0
        closed = np.zeros(n_cells, dtype=bool)
        sqrt2 = math.sqrt(2.0)
        hx, hy = abs(gc - sc), abs(gr - sr)
        h0 = max(hx, hy) + (sqrt2 - 1.0) * min(hx, hy)
        heap = [(h0, 0.0, start_i)]
        neighbours = (
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, sqrt2), (1, -1, sqrt2), (-1, 1, sqrt2), (1, 1, sqrt2),
        )
        found = False
        while heap:
            f, g, idx = heapq.heappop(heap)
            if closed[idx]:
                continue
            closed[idx] = True
            if idx == goal_i:
                found = True
                break
            r, c = divmod(idx, w)
            for dc, dr, step in neighbours:
                nc, nr = c + dc, r + dr
                if nc < 0 or nc >= w or nr < 0 or nr >= h:
                    continue
                nidx = nr * w + nc
                if closed[nidx] or blocked[nr, nc]:
                    continue
                # No cutting corners diagonally.
                if dc != 0 and dr != 0:
                    if blocked[r, nc] or blocked[nr, c]:
                        continue
                ng = g + step
                if ng < g_score[nidx]:
                    g_score[nidx] = ng
                    parent[nidx] = idx
                    hx, hy = abs(gc - nc), abs(gr - nr)
                    heur = max(hx, hy) + (sqrt2 - 1.0) * min(hx, hy)
                    heapq.heappush(heap, (ng + heur, ng, nidx))
        if not found:
            return None

        # Reconstruct cells
        cells: list[tuple[int, int]] = []
        cur = goal_i
        while cur != -1:
            r, c = divmod(cur, w)
            cells.append((c, r))
            if cur == start_i:
                break
            cur = int(parent[cur])
        cells.reverse()
        cells = self._smooth_cells(blocked, cells)

        # Convert cells back to world coordinates, keeping the exact requested
        # start/goal only when those cells are usable in the planning grid.
        pts: list[tuple[float, float]] = []
        for i, (c, r) in enumerate(cells):
            if i == 0:
                pts.append(start_pt)
            elif i == len(cells) - 1:
                pts.append(goal_pt)
            else:
                pts.append(self.pixel_to_world(c, r))
        # Drop duplicate/near-duplicate waypoints.
        clean: list[tuple[float, float]] = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 0.02:
                clean.append(p)
        return clean

    def _free_at(self, px: float, py: float) -> bool:
        c, r = int(round(px)), int(round(py))
        return 0 <= r < self.h and 0 <= c < self.w and bool(self.free[r, c])

    # ------------------------------------------------------------------ #
    # Coverage / frontiers (for SLAM Studio exploration)
    # ------------------------------------------------------------------ #
    def coverage(self) -> dict:
        """Return map coverage statistics (percent of all image pixels)."""
        total = max(1, self.h * self.w)
        free = int(self.free.sum())
        unknown = int(self.unknown.sum())
        wall = total - free - unknown
        return {
            "free_cells": free,
            "unknown_cells": unknown,
            "wall_cells": wall,
            "total_cells": total,
            "free_pct": 100.0 * free / total,
            "unknown_pct": 100.0 * unknown / total,
            "wall_pct": 100.0 * wall / total,
        }

    @staticmethod
    def _dilate8(mask: np.ndarray, iterations: int = 1) -> np.ndarray:
        out = mask.copy()
        for _ in range(max(0, int(iterations))):
            p = np.pad(out, 1, mode="constant", constant_values=False)
            out = (
                p[1:-1, 1:-1] | p[:-2, 1:-1] | p[2:, 1:-1]
                | p[1:-1, :-2] | p[1:-1, 2:]
                | p[:-2, :-2] | p[:-2, 2:] | p[2:, :-2] | p[2:, 2:]
            )
        return out

    def frontier_mask(self) -> np.ndarray:
        """Free cells touching unexplored (teal) space."""
        return self.free & self._dilate8(self.unknown, 1)

    def frontier_clusters(self, radius_m: float = 0.25,
                          min_cells: int = 4,
                          max_clusters: int = 60) -> list[dict]:
        """Find frontier clusters and a safe free goal cell for each.

        Each returned dict has pixel goal ``px, py`` (in inflated-safe free
        space near the frontier), ``size`` (frontier cells in the cluster) and
        ``centroid`` (pixel centroid of the frontier cells).
        """
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        fm = self.frontier_mask()
        h, w = fm.shape
        visited = np.zeros_like(fm, dtype=bool)
        clusters: list[list[tuple[int, int]]] = []
        stack: list[tuple[int, int]] = []
        for r, c in zip(*np.where(fm)):
            r, c = int(r), int(c)
            if visited[r, c]:
                continue
            visited[r, c] = True
            stack.append((r, c))
            cells: list[tuple[int, int]] = []
            while stack:
                rr, cc = stack.pop()
                cells.append((cc, rr))
                for dr in (-1, 0, 1):
                    nr = rr + dr
                    if nr < 0 or nr >= h:
                        continue
                    for dc in (-1, 0, 1):
                        nc = cc + dc
                        if (dc == 0 and dr == 0) or nc < 0 or nc >= w:
                            continue
                        if fm[nr, nc] and not visited[nr, nc]:
                            visited[nr, nc] = True
                            stack.append((nr, nc))
            if len(cells) >= min_cells:
                clusters.append(cells)
        clusters.sort(key=len, reverse=True)
        clusters = clusters[:max_clusters]
        blocked = self.inflate(radius_m)
        goals: list[dict] = []
        for cells in clusters:
            xs = [p[0] for p in cells]
            ys = [p[1] for p in cells]
            cx = sum(xs) / len(xs)
            cy = sum(ys) / len(ys)
            near = self._nearest_free(
                blocked, int(round(cx)), int(round(cy)), max_radius=80
            )
            if near is None:
                continue
            gx, gy = near
            goals.append({
                "px": float(gx), "py": float(gy), "size": len(cells),
                "centroid": (cx, cy),
            })
        return goals

    def frontier_goal(self, pose_xy: tuple[float, float],
                      radius_m: float = 0.25,
                      min_cells: int = 4,
                      max_clusters: int = 60,
                      avoid: Optional[list[tuple[float, float]]] = None,
                      avoid_dist: float = 0.45) -> Optional[dict]:
        """Pick the nearest reachable frontier goal from ``pose_xy``.

        ``avoid`` is a list of world points (recently tried goals) to skip
        when they are within ``avoid_dist`` metres. Returns the goal dict with
        world coordinates added (``wx, wy``) and ``path`` (A* path), or None.
        """
        if not self.calibrated:
            raise RuntimeError("map is not calibrated")
        clusters = self.frontier_clusters(radius_m, min_cells, max_clusters)
        if not clusters:
            return None
        px_pose, py_pose = self.world_to_pixel(*pose_xy)
        clusters.sort(key=lambda g: (g["px"] - px_pose) ** 2
                      + (g["py"] - py_pose) ** 2)
        avoid = avoid or []
        for g in clusters:
            wx, wy = self.pixel_to_world(g["px"], g["py"])
            if any(math.hypot(wx - ax, wy - ay) < avoid_dist
                   for ax, ay in avoid):
                continue
            if math.hypot(wx - pose_xy[0], wy - pose_xy[1]) < 0.25:
                continue
            path = self.plan(pose_xy, (wx, wy), radius_m)
            if path is None:
                continue
            g = dict(g)
            g["wx"], g["wy"] = wx, wy
            g["path"] = path
            return g
        return None

    # ------------------------------------------------------------------ #
    # Auto-calibration from live robot pose + laser scan
    # ------------------------------------------------------------------ #
    def _distance_to_dark(self, cap: float = 16.0) -> np.ndarray:
        """Approximate distance (in pixels) from every pixel to nearest dark pixel."""
        dark = self.gray < DARK_THRESHOLD
        if dark.sum() < 20:
            # Fall back to the boundary of free space if no dark walls exist.
            dark = self.free & ~_erode(self.free)
        dt = np.where(dark, 0.0, np.float32(cap))
        dt = dt.astype(np.float32)
        h, w = dt.shape
        for _ in range(int(cap)):
            padded = np.pad(dt, 1, mode="constant", constant_values=cap)
            cand = dt.copy()
            # 8-neighbour chamfer relaxation
            for dy, dx, cost in (
                (0, 1, 1.0), (0, -1, 1.0), (1, 0, 1.0), (-1, 0, 1.0),
                (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414),
            ):
                shifted = padded[1 + dy:1 + dy + h, 1 + dx:1 + dx + w] + cost
                np.minimum(cand, shifted, out=cand)
            if np.allclose(cand, dt):
                break
            dt = cand
        return dt

    def calibrate(self, pose: tuple[float, float, float],
                  laser_pts) -> Optional[dict]:
        """Fit (resolution, origin_x, origin_y) to align scan points with walls.

        Assumes the map image is axis-aligned with the world frame, x right and
        y up (image rows flipped). Returns dict with calibration + fit score,
        or None if no plausible fit was found.
        """
        pts = np.asarray(laser_pts, dtype=np.float64)
        if pts.ndim != 2 or len(pts) < 12:
            return None
        pts = pts[np.isfinite(pts).all(axis=1)]
        if len(pts) < 12:
            return None
        if len(pts) > 180:
            pts = pts[np.linspace(0, len(pts) - 1, 180).astype(int)]
        px0, py0 = float(pose[0]), float(pose[1])
        dt = self._distance_to_dark()
        h, w = self.h, self.w
        # Candidate robot pixels: free pixels on a coarse grid.
        free_ys, free_xs = np.where(self.free)
        stride = max(4, int(round(min(h, w) / 35.0)))
        cand = [(int(x), int(y)) for x, y in zip(free_xs, free_ys)
                if x % stride == 0 and y % stride == 0]
        if not cand:
            return None
        # Include the free-space centroid as well.
        cand.append((int(round(free_xs.mean())), int(round(free_ys.mean()))))

        def eval_params(res: float, ox: float, oy: float) -> float:
            if res < 0.01 or res > 0.25:
                return 1e6
            px = (pts[:, 0] - ox) / res
            py = (oy - pts[:, 1]) / res
            inside = (px >= 0) & (px < w - 1) & (py >= 0) & (py < h - 1)
            if inside.sum() < max(8, int(0.35 * len(pts))):
                return 1e6
            vals = np.full(len(pts), 8.0, dtype=np.float64)
            xi = np.round(px[inside]).astype(int)
            yi = np.round(py[inside]).astype(int)
            vals[inside] = np.minimum(dt[yi, xi], 8.0)
            vals.sort()
            k = max(1, int(0.85 * len(vals)))
            return float(vals[:k].mean() + 0.2 * vals.mean())

        res_candidates = (0.025, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.10,
                          0.12, 0.15)
        ranked = []
        for res in res_candidates:
            best = None
            for cpx, cpy in cand:
                ox = px0 - cpx * res
                oy = py0 + cpy * res
                sc = eval_params(res, ox, oy)
                if best is None or sc < best[0]:
                    best = (sc, res, ox, oy)
            ranked.append(best)
        ranked.sort(key=lambda t: t[0])
        best = ranked[0]

        # Refine the best few candidates with Nelder-Mead if scipy is available,
        # otherwise with a simple coordinate pattern search.
        starts = ranked[:3]
        try:
            from scipy import optimize  # type: ignore
            for sc, res, ox, oy in starts:
                r = optimize.minimize(
                    lambda v: eval_params(float(v[0]), float(v[1]), float(v[2])),
                    [res, ox, oy], method="Nelder-Mead",
                    options={"maxiter": 600, "xatol": 1e-4, "fatol": 1e-3},
                )
                cand_fit = (float(r.fun), float(r.x[0]), float(r.x[1]), float(r.x[2]))
                if cand_fit[0] < best[0]:
                    best = cand_fit
        except Exception:
            # Coordinate pattern search fallback.
            sc, res, ox, oy = best
            step = [0.005, 0.2, 0.2]
            for _ in range(120):
                improved = False
                for i in range(3):
                    for sgn in (-1.0, 1.0):
                        trial = [res, ox, oy]
                        trial[i] += sgn * step[i]
                        tsc = eval_params(*trial)
                        if tsc < sc:
                            sc, (res, ox, oy) = tsc, trial
                            improved = True
                            break
                if not improved:
                    step = [s * 0.5 for s in step]
                    if max(step) < 1e-4:
                        break
            best = (sc, res, ox, oy)

        sc, res, ox, oy = best
        # Sanity check: fitted robot pixel must be inside the image and free.
        rpx = (px0 - ox) / res
        rpy = (oy - py0) / res
        if not (0 <= rpx < w and 0 <= rpy < h):
            return None
        if sc >= 4.5:
            return None
        return {
            "resolution": res,
            "origin_x": ox,
            "origin_y": oy,
            "score": sc,
            "robot_pixel": (rpx, rpy),
        }


def _erode(mask: np.ndarray) -> np.ndarray:
    """Simple 4-neighbour erosion using numpy (no scipy required)."""
    out = mask.copy()
    out[1:, :] &= mask[:-1, :]
    out[:-1, :] &= mask[1:, :]
    out[:, 1:] &= mask[:, :-1]
    out[:, :-1] &= mask[:, 1:]
    out[0, :] = False
    out[-1, :] = False
    out[:, 0] = False
    out[:, -1] = False
    return out


def path_length(points) -> float:
    total = 0.0
    for a, b in zip(points, points[1:]):
        total += math.hypot(b[0] - a[0], b[1] - a[1])
    return total


def pick_lookahead(points, pose_xy: tuple[float, float],
                   lookahead: float = 0.35) -> tuple[float, float]:
    """Pick the point ``lookahead`` metres further along the path.

    The robot position is projected onto the path polyline to find its current
    progress, then the point at ``progress + lookahead`` (clamped to the end) is
    returned. This works even when the path has long straight segments and the
    robot has already moved past the first waypoint, so it never aims back at a
    previously passed point.
    """
    if not points:
        raise ValueError("empty path")
    pts = [(float(p[0]), float(p[1])) for p in points]
    if len(pts) == 1:
        return pts[0]
    x, y = float(pose_xy[0]), float(pose_xy[1])
    seg_len: list[float] = []
    for a, b in zip(pts, pts[1:]):
        seg_len.append(math.hypot(b[0] - a[0], b[1] - a[1]))
    total = sum(seg_len)
    if total <= 1e-9:
        return pts[-1]

    best_d2 = INF
    best_idx = 0
    best_t = 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        L2 = seg_len[i] * seg_len[i]
        if L2 <= 1e-12:
            t = 0.0
        else:
            t = ((x - a[0]) * (b[0] - a[0])
                 + (y - a[1]) * (b[1] - a[1])) / L2
            t = max(0.0, min(1.0, t))
        px = a[0] + (b[0] - a[0]) * t
        py = a[1] + (b[1] - a[1]) * t
        d2 = (x - px) * (x - px) + (y - py) * (y - py)
        if d2 < best_d2:
            best_d2, best_idx, best_t = d2, i, t

    progress = sum(seg_len[:best_idx]) + seg_len[best_idx] * best_t
    target_s = min(total, progress + max(0.0, float(lookahead)))
    acc = 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        L = seg_len[i]
        if L <= 1e-12:
            continue
        if target_s <= acc + L + 1e-9:
            u = (target_s - acc) / L
            return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)
        acc += L
    return pts[-1]
