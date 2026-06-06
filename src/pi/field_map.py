from __future__ import annotations

import json
import math
import threading
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence


class FieldMap:
    """Static competition-arena geometry (mm) + LiDAR->world transform.

    The arena is a *known, fixed* map loaded from field_map.json. World frame:
    origin = bottom-left, x -> right (0..size_x_mm), y -> up (0..size_y_mm),
    theta = degrees CCW from +x. This module owns the geometry served at
    /api/field/map and the polar-scan -> world-point transform used by
    /api/field/state. Pose correction (localization) lives in localization.py
    and reuses wall_segments() as its match target.
    """

    def __init__(self, path: Path, config_provider: Callable[[], Dict[str, Any]]) -> None:
        self.path = Path(path)
        self._config_provider = config_provider
        self._lock = threading.Lock()
        self._geometry: Dict[str, Any] = {}
        self._mtime: Optional[float] = None
        self._load()

    # --------------------------------------------------------------- geometry

    def _load(self) -> None:
        try:
            mtime = self.path.stat().st_mtime
        except OSError:
            mtime = None
        with self._lock:
            if self._geometry and mtime == self._mtime:
                return
            try:
                data = json.loads(self.path.read_text(encoding="utf-8"))
            except Exception as exc:
                # Keep the last good geometry if a hot reload fails; only fall back on first load.
                if not self._geometry:
                    self._geometry = self._fallback_geometry(str(exc))
                return
            self._geometry = data
            self._mtime = mtime

    def geometry(self) -> Dict[str, Any]:
        """Arena geometry dict (served verbatim by /api/field/map).

        Hot-reloads from disk when the file's mtime changes, so edits to
        field_map.json show up without restarting the app."""
        self._load()
        with self._lock:
            return dict(self._geometry)

    def wall_segments(self) -> List[Dict[str, Any]]:
        """Physical wall segments (mm) usable as the localization match target.

        Returns the outer boundary `walls` (segments) PLUS each physical `structure`
        block's 4 perimeter edges (rect -> 4 segments). Floor lines (painted,
        LiDAR-invisible) and display-only zone labels are excluded by design.
        """
        geom = self.geometry()
        segments: List[Dict[str, Any]] = [
            w for w in geom.get("walls", []) if w.get("usable_for_localization", True)
        ]
        for block in geom.get("structures", []):
            if not block.get("usable_for_localization", True):
                continue
            x, y = block.get("x_mm"), block.get("y_mm")
            w, h = block.get("w_mm"), block.get("h_mm")
            if None in (x, y, w, h):
                continue
            x2, y2 = x + w, y + h
            sid = block.get("id")
            segments.extend([
                {"x1_mm": x, "y1_mm": y, "x2_mm": x2, "y2_mm": y, "kind": "structure_edge", "structure_id": sid, "usable_for_localization": True},
                {"x1_mm": x2, "y1_mm": y, "x2_mm": x2, "y2_mm": y2, "kind": "structure_edge", "structure_id": sid, "usable_for_localization": True},
                {"x1_mm": x2, "y1_mm": y2, "x2_mm": x, "y2_mm": y2, "kind": "structure_edge", "structure_id": sid, "usable_for_localization": True},
                {"x1_mm": x, "y1_mm": y2, "x2_mm": x, "y2_mm": y, "kind": "structure_edge", "structure_id": sid, "usable_for_localization": True},
            ])
        return segments

    @staticmethod
    def _fallback_geometry(error: str) -> Dict[str, Any]:
        return {
            "version": 2,
            "units": "mm",
            "metadata": {
                "coordinate_system": {
                    "origin": "bottom_left", "x": "right", "y": "up", "theta": "ccw_from_+x_deg"
                },
                "error": f"field_map.json load failed: {error}",
            },
            "field": {"size_x_mm": 3400, "size_y_mm": 1400, "estimated": False},
            "start_finish": {
                "x_mm": 2900, "y_mm": 0, "w_mm": 500, "h_mm": 500, "label": "START/FINISH",
                "usable_for_localization": False
            },
            "structures": [],
            "zones": [],
            "walls": [],
            "floor_lines": [],
        }

    # -------------------------------------------------------------- transform

    def lidar_to_world(
        self,
        points_polar: Sequence[Sequence[float]],
        pose: Dict[str, Any],
        lidar_cfg: Optional[Dict[str, Any]] = None,
    ) -> List[List[float]]:
        """Map robot-frame polar scan points to world (map) coordinates in mm.

        points_polar: iterable of [angle_deg, distance_cm], already calibrated by the lidar
            reader (angle 0 = robot forward, +angle = left/CCW; distance in cm). Do NOT
            re-apply lidar.angle_offset_deg here -- it is already baked into the angle.
        pose: {x_mm, y_mm, theta_deg} robot pose in the world frame.
        lidar_cfg: lidar config block (offset_x_cm = forward, offset_y_cm = left mounting
            offset). Falls back to config_provider() when omitted.
        Returns [[wx_mm, wy_mm], ...].
        """
        if lidar_cfg is None:
            lidar_cfg = (self._config_provider() or {}).get("lidar", {})
        off_x = float(lidar_cfg.get("offset_x_cm", 0.0)) * 10.0  # forward, mm
        off_y = float(lidar_cfg.get("offset_y_cm", 0.0)) * 10.0  # left, mm

        px = float(pose.get("x_mm", 0.0))
        py = float(pose.get("y_mm", 0.0))
        th = math.radians(float(pose.get("theta_deg", 0.0)))
        cos_t = math.cos(th)
        sin_t = math.sin(th)

        world: List[List[float]] = []
        for point in points_polar:
            if point is None or len(point) < 2:
                continue
            a = math.radians(float(point[0]))
            d = float(point[1]) * 10.0  # cm -> mm
            # point in the robot frame (forward = +x_robot, left = +y_robot)
            rx = off_x + d * math.cos(a)
            ry = off_y + d * math.sin(a)
            # robot frame -> world frame (rotate by theta, translate by pose)
            wx = px + rx * cos_t - ry * sin_t
            wy = py + rx * sin_t + ry * cos_t
            world.append([round(wx, 1), round(wy, 1)])
        return world
