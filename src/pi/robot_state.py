from __future__ import annotations

import time
from copy import deepcopy
from threading import RLock
from typing import Any, Dict, Optional


DEFAULT_LIDAR = {
    "F": 999,
    "FL": 999,
    "FR": 999,
    "L": 999,
    "R": 999,
    "B": 999,
    "MIN": 999,
    "C": 0,
    "OK": False,
    "angle_bins": {
        "0": 999,
        "30": 999,
        "60": 999,
        "90": 999,
        "120": 999,
        "150": 999,
        "180": 999,
        "210": 999,
        "240": 999,
        "270": 999,
        "300": 999,
        "330": 999
    },
    "debug": {
        "reason": "not_started",
        "raw_points": 0,
        "valid_points": 0,
        "quality_filtered": 0,
        "distance_filtered": 0
    }
}


class RobotState:
    def __init__(self, log_limit: int = 100) -> None:
        self._lock = RLock()
        self._log_limit = log_limit
        self._state: Dict[str, Any] = {
            "mode": "IDLE",
            "timestamp_ms": self._now_ms(),
            "pose": {
                "x_cm": 0,
                "y_cm": 0,
                "heading_deg": 0,
                "confidence": "LOW"
            },
            "lidar": deepcopy(DEFAULT_LIDAR),
            "prizm_sensor": {
                "tcrt": "000",
                "front_cm": 999,
                "back_cm": 999,
                "left_cm": 999,
                "right_cm": 999
            },
            "safety": {
                "collision_risk": False,
                "serial_connected": False,
                "serial_ok": False,
                "ready_probe_status": "not_connected",
                "last_ready_probe_ms": None,
                "last_prizm_rx_line": None,
                "last_stop_reason": None
            },
            "command": {
                "active": None
            },
            "logs": {
                "prizm_recent": [],
                "pi_recent": []
            },
            "dashboard": {
                "config_editable": True
            }
        }

    def to_dict(self) -> Dict[str, Any]:
        with self._lock:
            self._touch()
            return deepcopy(self._state)

    def mode(self) -> str:
        with self._lock:
            return str(self._state["mode"])

    def set_mode(self, mode: str) -> None:
        with self._lock:
            self._state["mode"] = mode
            self._state["dashboard"]["config_editable"] = mode == "IDLE"
            self._touch()

    def set_active_command(self, command: Optional[str]) -> None:
        with self._lock:
            self._state["command"]["active"] = command
            self._touch()

    def try_begin_mode(self, mode: str, allowed_modes: tuple = ("IDLE",)) -> tuple:
        with self._lock:
            current = str(self._state["mode"])
            if current not in allowed_modes:
                return False, current
            self._state["mode"] = mode
            self._state["dashboard"]["config_editable"] = mode == "IDLE"
            self._touch()
            return True, current

    def set_mode_if_current(self, expected_modes: tuple, mode: str) -> bool:
        with self._lock:
            current = str(self._state["mode"])
            if current not in expected_modes:
                return False
            self._state["mode"] = mode
            self._state["dashboard"]["config_editable"] = mode == "IDLE"
            self._touch()
            return True

    def set_serial_connected(self, connected: bool) -> None:
        with self._lock:
            self._state["safety"]["serial_connected"] = bool(connected)
            if not connected:
                self._state["safety"]["serial_ok"] = False
                self._state["safety"]["ready_probe_status"] = "not_connected"
            self._touch()

    def set_serial_ok(self, ok: bool) -> None:
        with self._lock:
            self._state["safety"]["serial_ok"] = bool(ok)
            self._touch()

    def set_ready_probe_status(self, status: str, mark_attempt: bool = False) -> None:
        with self._lock:
            self._state["safety"]["ready_probe_status"] = status
            if mark_attempt:
                self._state["safety"]["last_ready_probe_ms"] = self._now_ms()
            self._touch()

    def set_last_prizm_rx_line(self, line: str) -> None:
        with self._lock:
            self._state["safety"]["last_prizm_rx_line"] = line
            self._touch()

    def set_last_stop_reason(self, reason: Optional[str]) -> None:
        with self._lock:
            self._state["safety"]["last_stop_reason"] = reason
            self._touch()

    def update_lidar(self, lidar: Dict[str, Any], min_front_clearance_cm: float) -> bool:
        with self._lock:
            merged = deepcopy(DEFAULT_LIDAR)
            merged.update(lidar or {})
            self._state["lidar"] = merged
            min_distance = merged.get("MIN", 999)
            collision = bool(merged.get("OK")) and min_distance != 999 and min_distance < min_front_clearance_cm
            self._state["safety"]["collision_risk"] = collision
            if collision:
                self._state["mode"] = "DANGER"
                self._state["dashboard"]["config_editable"] = False
            elif self._state["mode"] == "DANGER":
                self._state["mode"] = "IDLE"
                self._state["dashboard"]["config_editable"] = True
            self._touch()
            return collision

    def update_prizm_sensor(
        self,
        tcrt: str,
        front_cm: int,
        back_cm: int,
        left_cm: int,
        right_cm: int
    ) -> None:
        with self._lock:
            self._state["prizm_sensor"] = {
                "tcrt": tcrt,
                "front_cm": front_cm,
                "back_cm": back_cm,
                "left_cm": left_cm,
                "right_cm": right_cm
            }
            self._touch()

    def add_prizm_log(self, line: str) -> None:
        self._add_log("prizm_recent", line)

    def add_pi_log(self, line: str) -> None:
        self._add_log("pi_recent", line)

    def _add_log(self, key: str, line: str) -> None:
        if not line:
            return
        with self._lock:
            item = {
                "timestamp_ms": self._now_ms(),
                "line": line
            }
            logs = self._state["logs"][key]
            logs.append(item)
            if len(logs) > self._log_limit:
                del logs[:-self._log_limit]
            self._touch()

    def _touch(self) -> None:
        self._state["timestamp_ms"] = self._now_ms()

    @staticmethod
    def _now_ms() -> int:
        return int(time.time() * 1000)
