from __future__ import annotations

import json
import mimetypes
import posixpath
import time
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import RLock, Thread
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import unquote, urlparse


STOP_COMMAND = "STOP"
SAFE_COMMANDS = {"REQ_SENSOR"}
RISKY_COMMANDS = {
    "DRIVE_TEST",
    "TURN_LEFT",
    "TURN_RIGHT",
    "LIFT_UP",
    "LIFT_DOWN",
    "QR_SCAN",
    "BUZZER"
}
ALL_COMMANDS = {STOP_COMMAND} | SAFE_COMMANDS | RISKY_COMMANDS
PORT_RESTART_MESSAGE = "Port changes are applied after restarting main.py."


class ApiError(Exception):
    def __init__(self, status: int, error: str, detail: str = "") -> None:
        super().__init__(detail or error)
        self.status = status
        self.error = error
        self.detail = detail


class ConfigStore:
    def __init__(self, path: Path, initial_config: Dict[str, Any]) -> None:
        self.path = path
        self._lock = RLock()
        self._config = deepcopy(initial_config)

    def get(self) -> Dict[str, Any]:
        with self._lock:
            return deepcopy(self._config)

    def save(self, config: Dict[str, Any]) -> None:
        with self._lock:
            self.path.write_text(
                json.dumps(config, indent=2, ensure_ascii=False) + "\n",
                encoding="utf-8"
            )
            self._config = deepcopy(config)


def validate_config(config: Dict[str, Any]) -> List[str]:
    errors: List[str] = []

    def number(path: str) -> Optional[float]:
        current: Any = config
        for part in path.split("."):
            if not isinstance(current, dict) or part not in current:
                errors.append(f"{path} is missing")
                return None
            current = current[part]
        if not isinstance(current, (int, float)) or isinstance(current, bool):
            errors.append(f"{path} must be a number")
            return None
        return float(current)

    for path in ("field.width_cm", "field.length_cm", "robot.width_cm", "robot.length_cm"):
        value = number(path)
        if value is not None and value <= 0:
            errors.append(f"{path} must be greater than 0")

    for path in (
        "safety.min_front_clearance_cm",
        "safety.min_side_clearance_cm",
        "safety.slow_front_distance_cm"
    ):
        value = number(path)
        if value is not None and value <= 0:
            errors.append(f"{path} must be greater than 0")

    baudrate = number("prizm.baudrate")
    if baudrate is not None and baudrate != 9600:
        errors.append("prizm.baudrate must be 9600")

    ports = config.get("ports", {})
    if not isinstance(ports, dict):
        errors.append("ports must be an object")
        ports = {}
    for key in ("lidar", "prizm"):
        value = ports.get(key)
        if not isinstance(value, str) or not value.strip():
            errors.append(f"ports.{key} must be a non-empty string")

    angle_offset = number("lidar.angle_offset_deg")
    if angle_offset is not None and not -360 <= angle_offset <= 360:
        errors.append("lidar.angle_offset_deg must be between -360 and 360")

    lidar_min = number("lidar.min_distance_cm")
    lidar_max = number("lidar.max_distance_cm")
    if lidar_min is not None and lidar_min <= 0:
        errors.append("lidar.min_distance_cm must be greater than 0")
    if lidar_max is not None and lidar_min is not None and lidar_max <= lidar_min:
        errors.append("lidar.max_distance_cm must be greater than lidar.min_distance_cm")

    sector_deg = config.get("lidar", {}).get("sector_deg") if isinstance(config.get("lidar"), dict) else None
    if not isinstance(sector_deg, dict):
        errors.append("lidar.sector_deg must be an object")
    else:
        for key, value in sector_deg.items():
            if (
                not isinstance(value, list)
                or len(value) != 2
                or any(not isinstance(item, (int, float)) or isinstance(item, bool) for item in value)
            ):
                errors.append(f"lidar.sector_deg.{key} must be a two-number array")

    drive_limit = number("prizm.drive_power_limit")
    if drive_limit is not None and not 1 <= drive_limit <= 100:
        errors.append("prizm.drive_power_limit must be between 1 and 100")

    drive_power = number("prizm.drive_test_power")
    if drive_power is not None and drive_limit is not None and abs(drive_power) > drive_limit:
        errors.append("prizm.drive_test_power must not exceed drive_power_limit")

    drive_duration = number("prizm.drive_test_duration_sec")
    if drive_duration is not None and not 0 < drive_duration <= 3:
        errors.append("prizm.drive_test_duration_sec must be greater than 0 and no more than 3")

    turn_degree = number("prizm.turn_test_degree")
    if turn_degree is not None and not 1 <= turn_degree <= 360:
        errors.append("prizm.turn_test_degree must be between 1 and 360")

    areas = config.get("areas")
    if not isinstance(areas, dict):
        errors.append("areas must be an object")
    elif not isinstance(areas.get("zones"), list):
        errors.append("areas.zones must be an array")

    field_pose = config.get("field_pose")
    if field_pose is not None:
        if not isinstance(field_pose, dict):
            errors.append("field_pose must be an object")
        else:
            for key in ("x_mm", "y_mm", "theta_deg"):
                value = field_pose.get(key)
                if not isinstance(value, (int, float)) or isinstance(value, bool):
                    errors.append(f"field_pose.{key} must be a number")

    qr_map = config.get("qr_map")
    if not isinstance(qr_map, dict):
        errors.append("qr_map must be an object")
    else:
        for key, value in qr_map.items():
            if not isinstance(key, str):
                errors.append("qr_map keys must be strings")
            if not isinstance(value, int) or isinstance(value, bool) or not 1 <= value <= 6:
                errors.append(f"qr_map.{key} must be an integer from 1 to 6")

    return errors


def start_dashboard_server(
    host: str,
    port: int,
    static_dir: Path,
    state: Any,
    config_store: ConfigStore,
    prizm: Any,
    lidar: Any = None,
    field_map: Any = None,
    localizer: Any = None
) -> ThreadingHTTPServer:
    static_dir = static_dir.resolve()

    class DashboardHandler(BaseHTTPRequestHandler):
        server_version = "SmartRobotDashboard/0.1"

        def do_GET(self) -> None:
            try:
                self._do_GET()
            except ApiError as exc:
                self._send_json(exc.status, {"ok": False, "error": exc.error, "detail": exc.detail})
            except ValueError as exc:
                self._send_json(400, {"ok": False, "error": "BAD_REQUEST", "detail": str(exc)})
            except Exception as exc:
                state.add_pi_log(f"GET handler error: {exc}")
                self._send_json(500, {"ok": False, "error": "INTERNAL_ERROR", "detail": str(exc)})

        def _do_GET(self) -> None:
            parsed = urlparse(self.path)
            if parsed.path == "/api/state":
                self._send_json(200, state.to_dict())
                return
            if parsed.path == "/api/config":
                self._send_json(200, config_store.get())
                return
            if parsed.path == "/api/field/map":
                self._send_json(200, self._field_map_payload())
                return
            if parsed.path == "/api/field/state":
                self._send_json(200, self._field_state_payload())
                return
            if parsed.path == "/":
                self._serve_file(static_dir / "index.html")
                return
            self._serve_static(parsed.path)

        def _field_map_payload(self) -> Dict[str, Any]:
            if field_map is None:
                return {"error": "field map not configured"}
            return field_map.geometry()

        def _field_state_payload(self) -> Dict[str, Any]:
            pose = localizer.current_pose() if localizer is not None else {}
            scan: Dict[str, Any] = {"points": [], "count": 0, "stale": True, "age_sec": None, "ok": False}
            if lidar is not None:
                raw = lidar.get_latest_points()
                points = (
                    field_map.lidar_to_world(raw.get("points", []), pose, config_store.get().get("lidar", {}))
                    if field_map is not None else []
                )
                stale = bool(raw.get("stale", True))
                scan = {
                    "points": points,
                    "count": int(raw.get("count", len(points))),
                    "stale": stale,
                    "age_sec": raw.get("age_sec"),
                    "ok": (not stale) and int(raw.get("count", 0)) > 0,
                }
            return {"timestamp_ms": int(time.time() * 1000), "pose": pose, "scan": scan}

        def do_POST(self) -> None:
            try:
                self._do_POST()
            except ApiError as exc:
                self._send_json(exc.status, {"ok": False, "error": exc.error, "detail": exc.detail})
            except ValueError as exc:
                self._send_json(400, {"ok": False, "error": "BAD_REQUEST", "detail": str(exc)})
            except Exception as exc:
                state.add_pi_log(f"POST handler error: {exc}")
                self._send_json(500, {"ok": False, "error": "INTERNAL_ERROR", "detail": str(exc)})

        def _do_POST(self) -> None:
            parsed = urlparse(self.path)
            body = self._read_json()
            if parsed.path == "/api/config":
                self._handle_config_post(body)
                return
            if parsed.path == "/api/command":
                self._handle_command_post(body)
                return
            self._send_json(404, {"ok": False, "error": "NOT_FOUND"})

        def log_message(self, fmt: str, *args: Any) -> None:
            state.add_pi_log("HTTP " + (fmt % args))

        def _handle_config_post(self, body: Dict[str, Any]) -> None:
            if state.mode() != "IDLE":
                self._send_json(409, {"ok": False, "error": "CONFIG_LOCKED"})
                return

            config = body.get("config", body)
            if not isinstance(config, dict):
                self._send_json(400, {"ok": False, "error": "BAD_CONFIG"})
                return

            errors = validate_config(config)
            if errors:
                self._send_json(400, {"ok": False, "errors": errors})
                return

            old_config = config_store.get()
            restart_required = config.get("ports") != old_config.get("ports")
            config_store.save(config)
            if hasattr(prizm, "config"):
                prizm.config = config_store.get()
            state.add_pi_log("Config saved from dashboard")
            self._send_json(200, {
                "ok": True,
                "config": config_store.get(),
                "restart_required": restart_required,
                "message": PORT_RESTART_MESSAGE
            })

        def _handle_command_post(self, body: Dict[str, Any]) -> None:
            command = str(body.get("command", "")).strip().upper()
            if not command:
                self._send_json(400, {"ok": False, "error": "MISSING_COMMAND"})
                return

            if command not in ALL_COMMANDS:
                self._send_json(400, {"ok": False, "error": "UNKNOWN_COMMAND"})
                return

            mode = state.mode()
            ready = bool(getattr(prizm, "ready", False))
            connected = bool(getattr(prizm, "connected", False))
            print(
                f"[DASHBOARD] cmd={command} mode={mode} ready={ready} connected={connected}",
                flush=True
            )
            state.add_pi_log(f"DASHBOARD cmd={command} mode={mode} ready={ready}")

            if not connected:
                self._send_json(503, {"ok": False, "error": "PRIZM_NOT_CONNECTED"})
                return

            cfg = config_store.get()
            prizm.config = cfg
            if command == "STOP":
                result = prizm.send_stop()
            elif command == "REQ_SENSOR":
                if state.mode() != "IDLE" or getattr(prizm, "is_drive_test_running", lambda: False)():
                    self._send_json(409, {"ok": False, "error": "COMMAND_LOCKED", "mode": state.mode()})
                    return
                result = prizm.request_sensor()
            elif command == "DRIVE_TEST":
                self._require_idle_and_ready()
                power = int(cfg.get("prizm", {}).get("drive_test_power", 20))
                duration = float(cfg.get("prizm", {}).get("drive_test_duration_sec", 1.0))
                result = prizm.start_drive_test(power, power, duration)
            elif command == "QR_SCAN":
                self._require_idle_and_ready()
                wait_sec = min(max(float(cfg.get("prizm", {}).get("qr_timeout_ms", 4000)) / 1000.0 + 0.5, 0.5), 6.0)
                result = prizm.run_busy_command("QR_SCAN", "CMD:QR", wait_sec=wait_sec)
            elif command == "TURN_LEFT":
                self._require_idle_and_ready()
                degree = int(cfg.get("prizm", {}).get("turn_test_degree", 90))
                result = prizm.run_busy_command("TURN_LEFT", f"CMD:TURN,L,{degree}", wait_sec=10.5)
            elif command == "TURN_RIGHT":
                self._require_idle_and_ready()
                degree = int(cfg.get("prizm", {}).get("turn_test_degree", 90))
                result = prizm.run_busy_command("TURN_RIGHT", f"CMD:TURN,R,{degree}", wait_sec=10.5)
            elif command == "LIFT_UP":
                self._require_idle_and_ready()
                result = prizm.run_busy_command("LIFT_UP", "CMD:LIFT,UP", wait_sec=3.5)
            elif command == "LIFT_DOWN":
                self._require_idle_and_ready()
                result = prizm.run_busy_command("LIFT_DOWN", "CMD:LIFT,DOWN", wait_sec=3.5)
            elif command == "BUZZER":
                self._require_idle_and_ready()
                result = prizm.run_busy_command("BUZZER", "CMD:BUZZER", wait_sec=1.5)
            else:
                self._send_json(400, {"ok": False, "error": "UNKNOWN_COMMAND"})
                return

            self._send_json(200 if result.get("ok") else 500, result)

        def _require_idle_and_ready(self) -> None:
            if state.mode() != "IDLE":
                raise ApiError(409, "COMMAND_LOCKED", state.mode())
            if getattr(prizm, "is_drive_test_running", lambda: False)():
                raise ApiError(409, "COMMAND_LOCKED", "DRIVE_TEST")
            if not getattr(prizm, "ready", False):
                raise ApiError(503, "PRIZM_NOT_READY")

        def _serve_static(self, request_path: str) -> None:
            clean = posixpath.normpath(unquote(request_path)).lstrip("/")
            target = (static_dir / clean).resolve()
            if static_dir not in target.parents and target != static_dir:
                self._send_json(403, {"ok": False, "error": "FORBIDDEN"})
                return
            self._serve_file(target)

        def _serve_file(self, path: Path) -> None:
            if not path.exists() or not path.is_file():
                self._send_json(404, {"ok": False, "error": "NOT_FOUND"})
                return
            content = path.read_bytes()
            mime, _ = mimetypes.guess_type(str(path))
            self.send_response(200)
            self.send_header("Content-Type", mime or "application/octet-stream")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def _read_json(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            try:
                parsed = json.loads(raw.decode("utf-8"))
                return parsed if isinstance(parsed, dict) else {}
            except json.JSONDecodeError:
                raise ValueError("invalid JSON body")

        def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    server = ThreadingHTTPServer((host, port), DashboardHandler)
    thread = Thread(target=server.serve_forever, daemon=True)
    thread.start()
    state.add_pi_log(f"Dashboard listening on http://{host}:{port}")
    print(f"[DASHBOARD] Listening on http://{host}:{port}", flush=True)
    return server
