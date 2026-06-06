from __future__ import annotations

import threading
import time
from typing import Any, Callable, Dict, List, Optional


DEFAULT_POSE = {"x_mm": 3150.0, "y_mm": 250.0, "theta_deg": 90.0}
POLL_INTERVAL_SEC = 0.25
LOG_INTERVAL_SEC = 5.0


class Localizer:
    """Pose provider + the wiring seam for future scan-to-map localization.

    Phase 1 (now): the robot pose is *known and fixed* (config.field_pose).
    current_pose() is the single source of pose truth that /api/field/state reads.

    Phase 2 (later): fill in update() with scan-vs-wall_segments matching that sets
    self._corrected. The call flow is already wired so only this file changes:
      * a dedicated worker thread (start/stop) feeds ONLY fresh LiDAR scans into
        update() -- never stale scans, and never on the PRIZM/main or dashboard threads,
        so heavy matching later cannot block command servicing or HTTP responses;
      * the dashboard only ever reads current_pose().
    """

    def __init__(self, field_map: Any, config_provider: Callable[[], Dict[str, Any]]) -> None:
        self._field_map = field_map
        self._config_provider = config_provider
        self._lock = threading.Lock()
        self._corrected: Optional[Dict[str, Any]] = None  # set by update() in the next phase

        # Worker wiring (Phase 2 seam).
        self._lidar: Optional[Any] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._updates = 0   # fresh scans fed to update()
        self._skips = 0     # stale/empty scans guarded out
        self._last_log = 0.0

    # ------------------------------------------------------------------- pose

    def current_pose(self) -> Dict[str, Any]:
        """Robot pose in the world frame: {x_mm, y_mm, theta_deg, confidence, source}."""
        with self._lock:
            if self._corrected is not None:
                return dict(self._corrected)
        cfg = (self._config_provider() or {}).get("field_pose", {}) or {}
        return {
            "x_mm": float(cfg.get("x_mm", DEFAULT_POSE["x_mm"])),
            "y_mm": float(cfg.get("y_mm", DEFAULT_POSE["y_mm"])),
            "theta_deg": float(cfg.get("theta_deg", DEFAULT_POSE["theta_deg"])),
            "confidence": str(cfg.get("confidence", "KNOWN")),
            "source": str(cfg.get("source", "known_start")),
        }

    def update(self, scan_points_polar: List[List[float]]) -> Dict[str, Any]:
        """No-op stub for Phase 1. Next phase: match scan_points_polar against
        self._field_map.wall_segments() and set self._corrected (under self._lock).

        Callers must pass ONLY fresh, non-empty scans -- poll_once() guarantees this.
        Returns the current pose so the call site can already use it.
        """
        return self.current_pose()

    # ----------------------------------------------------------------- worker

    def start(self, lidar: Any) -> None:
        """Start the background worker that feeds fresh scans into update()."""
        self._lidar = lidar
        if self._thread is not None and self._thread.is_alive():
            return
        self._running = True
        self._thread = threading.Thread(target=self._run, name="localizer", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def _run(self) -> None:
        while self._running:
            self.poll_once()
            time.sleep(POLL_INTERVAL_SEC)

    def poll_once(self) -> bool:
        """Pull the latest scan and feed update() only if it is FRESH and non-empty.

        Returns True if update() was called (fresh scan), False if guarded out
        (stale/empty). Stale scans never reach localization. Exposed (not just used
        inside the thread loop) so the guard is unit-testable without timing races.
        """
        lidar = self._lidar
        if lidar is None:
            return False
        try:
            raw = lidar.get_latest_points()
        except Exception:
            self._skips += 1
            return False
        if raw.get("stale", True) or not raw.get("points"):
            self._skips += 1
            return False
        self.update(raw["points"])
        self._updates += 1
        self._maybe_log()
        return True

    def stats(self) -> Dict[str, int]:
        return {"updates": self._updates, "skips": self._skips}

    def _maybe_log(self) -> None:
        now = time.monotonic()
        if now - self._last_log < LOG_INTERVAL_SEC:
            return
        self._last_log = now
        print(
            f"[LOCALIZER] fresh updates={self._updates} skips={self._skips} (no-op stub)",
            flush=True,
        )
