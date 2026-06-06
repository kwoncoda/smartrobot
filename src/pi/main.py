from __future__ import annotations

import json
import signal
import time
from pathlib import Path
from typing import Any, Dict

from dashboard_server import ConfigStore, start_dashboard_server
from field_map import FieldMap
from lidar_reader import LidarReader
from localization import Localizer
from prizm_serial import PrizmSerial
from robot_state import RobotState


BASE_DIR = Path(__file__).resolve().parent
CONFIG_PATH = BASE_DIR / "config.json"
FIELD_MAP_PATH = BASE_DIR / "field_map.json"
STATIC_DIR = BASE_DIR / "static"
DASHBOARD_HOST = "0.0.0.0"
DASHBOARD_PORT = 8000


def console(message: str) -> None:
    print(message, flush=True)


def load_config() -> Dict[str, Any]:
    return json.loads(CONFIG_PATH.read_text(encoding="utf-8"))


def wait_for_prizm_ready(prizm: PrizmSerial, state: RobotState, timeout_sec: float = 5.0) -> bool:
    """Give PRIZM a quiet window (before LIDAR starts) to surface READY/probe.

    The LIDAR runs in its own thread, but we still start it only after PRIZM is
    ready so the boot/READY exchange is never starved on the very first seconds.
    """
    if not prizm.connected:
        return False
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline and not prizm.ready:
        try:
            prizm.read_available_lines()
            if prizm.connected and not prizm.ready:
                prizm.probe_ready()
        except Exception as exc:
            state.add_pi_log(f"PRIZM ready-wait error: {exc}")
        time.sleep(0.1)
    return prizm.ready


def main() -> None:
    console("[SYSTEM] SmartRobot Pi MVP starting")
    config = load_config()
    console(f"[CONFIG] Loaded: {CONFIG_PATH}")
    console(f"[CONFIG] Ports: lidar={config.get('ports', {}).get('lidar')} prizm={config.get('ports', {}).get('prizm')}")
    state = RobotState()
    config_store = ConfigStore(CONFIG_PATH, config)

    prizm = PrizmSerial(config_store.get(), state)
    lidar = LidarReader(config_store.get(), state)
    field_map = FieldMap(FIELD_MAP_PATH, config_store.get)
    localizer = Localizer(field_map, config_store.get)
    server = start_dashboard_server(
        DASHBOARD_HOST,
        DASHBOARD_PORT,
        STATIC_DIR,
        state,
        config_store,
        prizm,
        lidar,
        field_map,
        localizer
    )

    running = True

    def request_shutdown(signum: int, frame: Any) -> None:
        nonlocal running
        state.add_pi_log(f"Shutdown requested by signal {signum}")
        console("[SYSTEM] Shutdown requested")
        running = False

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)

    try:
        # PRIZM first: open + wait for READY in a quiet window, THEN start LIDAR.
        prizm.connect()
        console("=" * 60)
        console("[SYSTEM] >>> Press the green START button on PRIZM now <<<")
        console("[SYSTEM] Waiting for PRIZM READY before starting LIDAR...")
        console("=" * 60)
        if wait_for_prizm_ready(prizm, state, 10.0):
            console("[SYSTEM] PRIZM ready")
        else:
            console("[SYSTEM] PRIZM not ready yet; main loop will keep probing")

        # LIDAR runs in its own daemon thread so it never blocks PRIZM servicing.
        if lidar.connect():
            lidar.start()

        # Localization worker: feeds ONLY fresh scans into localizer.update(), off the
        # PRIZM/main and dashboard threads. No-op until the matching algorithm lands.
        localizer.start(lidar)

        last_sensor_request = 0.0
        last_loop_log = 0.0
        collision_stop_sent = False

        while running:
            loop_started = time.monotonic()
            cfg = config_store.get()
            prizm.config = cfg
            lidar.config = cfg

            t_prizm = time.monotonic()
            try:
                if not prizm.connected:
                    prizm.attempt_reconnect()  # bounded/throttled self-heal
                prizm.read_available_lines()
                if prizm.connected and not prizm.ready:
                    prizm.probe_ready()
            except Exception as exc:
                state.add_pi_log(f"PRIZM polling error: {exc}")
            prizm_ms = (time.monotonic() - t_prizm) * 1000

            t_lidar = time.monotonic()
            try:
                # Non-blocking: the lidar thread keeps this cache fresh.
                summary = lidar.get_latest_summary()
                min_front_clearance = float(cfg.get("safety", {}).get("min_front_clearance_cm", 20))
                collision = state.update_lidar(summary, min_front_clearance)
                if collision and not collision_stop_sent:
                    state.add_pi_log("Collision risk detected; sending CMD:STOP")
                    prizm.send_stop(
                        reason="LIDAR_MIN_CLEARANCE",
                        mode_after_stop="DANGER"
                    )
                    collision_stop_sent = True
                elif not collision:
                    collision_stop_sent = False
            except Exception as exc:
                state.add_pi_log(f"LIDAR polling error: {exc}")
            lidar_ms = (time.monotonic() - t_lidar) * 1000

            now = time.monotonic()
            if prizm.connected and prizm.ready and state.mode() == "IDLE" and now - last_sensor_request >= 1.0:
                try:
                    prizm.request_sensor()
                except Exception as exc:
                    state.add_pi_log(f"REQ:SENSOR failed: {exc}")
                last_sensor_request = now

            # Throttled timing log: lidar_ms should now be ~0ms (cache read), proving the
            # lidar no longer blocks PRIZM servicing.
            if now - last_loop_log >= 1.0:
                console(
                    f"[LOOP] dur={(time.monotonic() - loop_started) * 1000:.0f}ms "
                    f"prizm={prizm_ms:.0f}ms lidar={lidar_ms:.0f}ms "
                    f"ready={prizm.ready} mode={state.mode()}"
                )
                last_loop_log = now

            elapsed = time.monotonic() - loop_started
            time.sleep(max(0.05, 0.2 - elapsed))
    finally:
        state.add_pi_log("Stopping hardware interfaces")
        try:
            localizer.stop()
        except Exception as exc:
            state.add_pi_log(f"Localizer stop error: {exc}")
        try:
            console("[SYSTEM] Sending CMD:STOP to PRIZM")
            prizm.close()
        except Exception as exc:
            state.add_pi_log(f"PRIZM close error: {exc}")
            console(f"[SYSTEM] PRIZM close error: {exc}")
        try:
            console("[SYSTEM] Stopping RPLIDAR motor")
            lidar.close()
        except Exception as exc:
            state.add_pi_log(f"RPLIDAR close error: {exc}")
            console(f"[SYSTEM] RPLIDAR close error: {exc}")
        try:
            server.shutdown()
            server.server_close()
        except Exception as exc:
            state.add_pi_log(f"Dashboard shutdown error: {exc}")
            console(f"[SYSTEM] Dashboard shutdown error: {exc}")
        console("[SYSTEM] Shutdown complete")


if __name__ == "__main__":
    main()
