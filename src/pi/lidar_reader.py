from __future__ import annotations

import statistics
import threading
import time
from copy import deepcopy
from typing import Any, Dict, Iterable, List, Optional, Tuple


# A healthy scan window completes in ~0.1-0.25s. If get_latest_summary() is asked for
# data older than this, we report OK=false so the main loop treats lidar as unavailable.
STALE_AFTER_SEC = 1.5
WINDOW_MAX_MEASURES = 720
# Cap the raw points published to the dashboard overlay (a full window can be ~720). 360 is plenty.
MAX_PUBLISHED_POINTS = 360
WINDOW_MAX_SECONDS = 0.25
RECONNECT_MIN_INTERVAL_SEC = 2.0


class LidarReader:
    """RPLIDAR reader.

    The scan loop runs in its OWN daemon thread (start()) and publishes the latest
    direction summary into an internal cache. The main loop reads that cache via
    get_latest_summary() and never blocks on the lidar serial port. This decouples
    lidar reads from PRIZM command/READY servicing (the root cause of the
    "PRIZM breaks when lidar attached" symptom).
    """

    def __init__(self, config: Dict[str, Any], state: Optional[Any] = None) -> None:
        self.config = config
        self.state = state
        self.port = config.get("ports", {}).get("lidar", "/dev/ttyUSB0")
        self.lidar = None
        self.iterator = None
        self.connected = False
        self.last_summary = self.empty_summary()

        self._summary_lock = threading.Lock()
        self._latest_summary = self.empty_summary()
        self._latest_monotonic = 0.0
        self._latest_points: List[Tuple[float, float]] = []
        self._latest_points_monotonic = 0.0
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._thread_started_monotonic = 0.0
        self._first_data_logged = False
        self._last_reconnect_monotonic = 0.0
        self._last_summary_log = 0.0

    def _console(self, message: str) -> None:
        print(message, flush=True)

    def _timeout_sec(self) -> float:
        return float(self.config.get("lidar", {}).get("serial_timeout_sec", 0.5))

    # ------------------------------------------------------------------ connect

    def connect(self) -> bool:
        self.port = self.config.get("ports", {}).get("lidar", self.port)
        timeout = self._timeout_sec()
        self._console(f"[LIDAR] Port: {self.port}")
        self._console(f"[LIDAR] Connecting... (timeout={timeout}s)")
        try:
            from rplidar import RPLidar
        except Exception as exc:
            self._log(f"RPLIDAR package unavailable: {exc}")
            self._console(f"[LIDAR] Error: package unavailable: {exc}")
            return False

        try:
            self.lidar = RPLidar(self.port, timeout=timeout)
        except Exception as exc:
            self.connected = False
            self._log(f"RPLIDAR open failed on {self.port}: {exc}")
            self._console(f"[LIDAR] Error: open failed on {self.port}: {exc}")
            return False

        # Handshake. This is what distinguishes a real LIDAR from a wrong/swapped port
        # (e.g. the PRIZM port). If this fails, fail the connect loudly instead of
        # silently entering a hanging iter_measures().
        try:
            info = self.lidar.get_info()
            health = self.lidar.get_health()
            self._console(f"[LIDAR] port open {self.port}; info={info} health={health}")
            self._log(f"RPLIDAR connected on {self.port}; info={info} health={health}")
        except Exception as exc:
            self._console(
                f"[LIDAR] Error: handshake failed on {self.port}: {exc} "
                f"(wrong port? swapped with PRIZM? check /dev/serial/by-id)"
            )
            self._log(f"RPLIDAR handshake failed on {self.port}: {exc}")
            self._teardown_device()
            return False

        try:
            self.iterator = self.lidar.iter_measures("normal", 3000)
        except Exception as exc:
            self._console(f"[LIDAR] Error: iter_measures failed: {exc}")
            self._log(f"RPLIDAR iter_measures failed: {exc}")
            self._teardown_device()
            return False

        self.connected = True
        self._console("[LIDAR] Scan iterator ready")
        return True

    # ------------------------------------------------------------------- thread

    def start(self) -> bool:
        """Start the background scan thread. Call after a successful connect()."""
        if not self.connected:
            self._console("[LIDAR] start() skipped: not connected")
            return False
        if self._thread is not None and self._thread.is_alive():
            return True
        self._running = True
        self._thread_started_monotonic = time.monotonic()
        self._first_data_logged = False
        self._thread = threading.Thread(target=self._scan_loop, name="lidar-scan", daemon=True)
        self._thread.start()
        self._console("[LIDAR] scan thread started")
        return True

    def _scan_loop(self) -> None:
        consecutive_failures = 0
        while self._running:
            if not self.connected:
                self._store_summary(self._error_summary("not_connected"))
                self._clear_points()
                self._throttled_reconnect()
                time.sleep(0.2)
                continue
            try:
                summary, measures = self._read_window()
                self._store_summary(summary)
                self._store_points(measures)
                if not self._first_data_logged and summary.get("debug", {}).get("raw_points", 0) > 0:
                    self._first_data_logged = True
                    elapsed = time.monotonic() - self._thread_started_monotonic
                    self._console(f"[LIDAR] first scan data after {elapsed:.2f}s")
                if summary.get("debug", {}).get("reason") == "no_scan_data":
                    consecutive_failures += 1
                else:
                    consecutive_failures = 0
            except Exception as exc:
                consecutive_failures += 1
                self._log(f"RPLIDAR read failed: {exc}")
                self._console(f"[LIDAR] Error: read failed: {exc}; reinit iterator")
                self._store_summary(self._error_summary(f"read_error:{type(exc).__name__}"))
                self._clear_points()
                self._reinit_iterator()
            if consecutive_failures >= 5:
                self._console("[LIDAR] too many failed/empty reads; full reconnect")
                self.connected = False
                consecutive_failures = 0
        self._console("[LIDAR] scan thread stopping")

    def get_latest_summary(self, stale_after_sec: float = STALE_AFTER_SEC) -> Dict[str, Any]:
        """Non-blocking: return the most recent cached summary. Marks OK=false if stale."""
        with self._summary_lock:
            summary = deepcopy(self._latest_summary)
            last = self._latest_monotonic
        if last == 0.0:
            return summary  # thread never produced data yet
        age = time.monotonic() - last
        if age > stale_after_sec:
            summary["OK"] = False
            debug = summary.setdefault("debug", {})
            debug["reason"] = "stale_no_recent_scan"
            debug["age_sec"] = round(age, 2)
        return summary

    def _store_summary(self, summary: Dict[str, Any]) -> None:
        with self._summary_lock:
            self._latest_summary = summary
            self._latest_monotonic = time.monotonic()
        self.last_summary = summary
        self._log_summary_if_needed(summary)

    def _store_points(self, measures: List[Tuple[float, float]]) -> None:
        points = measures
        if len(points) > MAX_PUBLISHED_POINTS:
            step = len(points) // MAX_PUBLISHED_POINTS + 1
            points = points[::step]
        with self._summary_lock:
            self._latest_points = list(points)
            self._latest_points_monotonic = time.monotonic()

    def _clear_points(self) -> None:
        """Drop cached scan points (on disconnect/error) so nothing stale is ever served."""
        with self._summary_lock:
            self._latest_points = []
            self._latest_points_monotonic = 0.0

    def get_latest_points(self, stale_after_sec: float = STALE_AFTER_SEC) -> Dict[str, Any]:
        """Non-blocking: latest raw scan points as [angle_deg, distance_cm] in the robot frame.

        Policy: a stale or never-seen scan returns NO points. We never surface a stale scan,
        so the dashboard shows no ghost overlay and localization never consumes old data.
        Angles already include lidar.angle_offset_deg and distances are min/max/quality
        filtered (see _parse_measure), so callers must NOT re-apply the offset.
        """
        with self._summary_lock:
            points = list(self._latest_points)
            last = self._latest_points_monotonic
        if last == 0.0:
            return {"points": [], "count": 0, "stale": True, "age_sec": None}
        age = time.monotonic() - last
        if age > stale_after_sec:
            return {"points": [], "count": 0, "stale": True, "age_sec": round(age, 2)}
        return {
            "points": [[round(a, 1), round(d, 1)] for a, d in points],
            "count": len(points),
            "stale": False,
            "age_sec": round(age, 2),
        }

    def _error_summary(self, reason: str) -> Dict[str, Any]:
        summary = self.empty_summary()
        summary["debug"]["reason"] = reason
        return summary

    def _reinit_iterator(self) -> None:
        if self.lidar is None:
            self.connected = False
            return
        try:
            self.lidar.stop()
        except Exception:
            pass
        try:
            self.lidar.clean_input()
        except Exception:
            pass
        try:
            self.iterator = self.lidar.iter_measures("normal", 3000)
        except Exception as exc:
            self._console(f"[LIDAR] Error: reinit iterator failed: {exc}")
            self.connected = False

    def _throttled_reconnect(self) -> None:
        now = time.monotonic()
        if now - self._last_reconnect_monotonic < RECONNECT_MIN_INTERVAL_SEC:
            return
        self._last_reconnect_monotonic = now
        self._console("[LIDAR] attempting reconnect...")
        self._teardown_device()
        self.connect()

    # --------------------------------------------------------------------- read

    def _read_window(
        self,
        max_measures: int = WINDOW_MAX_MEASURES,
        max_seconds: float = WINDOW_MAX_SECONDS
    ) -> Tuple[Dict[str, Any], List[Tuple[float, float]]]:
        """Gather one window of measures. next() may block up to the serial timeout, but
        because this runs in the lidar thread it never stalls PRIZM servicing.

        Returns (summary, raw_measures) where raw_measures is the list of
        (angle_deg, distance_cm) points in the robot frame (angle already calibrated)."""
        measures: List[Tuple[float, float]] = []
        stats = {
            "raw_points": 0,
            "valid_points": 0,
            "quality_filtered": 0,
            "distance_filtered": 0,
            "parse_errors": 0
        }
        start = time.monotonic()
        while len(measures) < max_measures and time.monotonic() - start < max_seconds:
            item = next(self.iterator)  # may raise -> handled by _scan_loop
            parsed = self._parse_measure(item, stats)
            if parsed is not None:
                measures.append(parsed)
        return self.summarize(measures, stats), measures

    def read_once(self, max_measures: int = WINDOW_MAX_MEASURES, max_seconds: float = WINDOW_MAX_SECONDS) -> Dict[str, Any]:
        """Single-shot read for standalone/manual use (not used by the threaded main loop)."""
        if not self.connected or self.iterator is None:
            self.last_summary = self._error_summary("not_connected")
            return self.last_summary
        try:
            summary, measures = self._read_window(max_measures, max_seconds)
            self._store_points(measures)
        except StopIteration:
            self.connected = False
            self._log("RPLIDAR iterator stopped")
            self._console("[LIDAR] Error: iterator stopped")
            summary = self._error_summary("iterator_stopped")
            self._clear_points()
        except Exception as exc:
            self.connected = False
            self._log(f"RPLIDAR read failed: {exc}")
            self._console(f"[LIDAR] Error: read failed: {exc}")
            summary = self._error_summary(f"read_error:{type(exc).__name__}")
            self._clear_points()
        self.last_summary = summary
        self._log_summary_if_needed(summary)
        return summary

    def summarize(self, measures: Iterable[Tuple[float, float]], stats: Optional[Dict[str, int]] = None) -> Dict[str, Any]:
        lidar_cfg = self.config.get("lidar", {})
        invalid = int(lidar_cfg.get("invalid_distance_cm", 999))
        sector_cfg = lidar_cfg.get("sector_deg", {})
        stats = stats or {
            "raw_points": 0,
            "valid_points": 0,
            "quality_filtered": 0,
            "distance_filtered": 0,
            "parse_errors": 0
        }
        values = list(measures)
        summary: Dict[str, Any] = {}

        for key in ("F", "FL", "FR", "L", "R", "B"):
            summary[key] = self._sector_value(values, sector_cfg.get(key), invalid, use_min=False)

        summary["MIN"] = self._sector_value(values, sector_cfg.get("MIN"), invalid, use_min=True)
        if summary["L"] == invalid or summary["R"] == invalid:
            summary["C"] = 0
        else:
            summary["C"] = round(summary["R"] - summary["L"], 1)
        summary["OK"] = any(summary[key] != invalid for key in ("F", "FL", "FR", "L", "R", "B", "MIN"))
        summary["angle_bins"] = self._angle_bins(values, invalid)
        stats["valid_points"] = len(values)
        reason = "ok"
        if stats["raw_points"] == 0:
            reason = "no_scan_data"
        elif len(values) == 0:
            if stats["quality_filtered"] >= stats["distance_filtered"]:
                reason = "no_valid_points_quality_filter"
            else:
                reason = "no_valid_points_distance_filter"
        elif not summary["OK"]:
            reason = "all_sectors_invalid"
        summary["debug"] = {
            "reason": reason,
            "raw_points": stats["raw_points"],
            "valid_points": len(values),
            "quality_filtered": stats["quality_filtered"],
            "distance_filtered": stats["distance_filtered"],
            "parse_errors": stats["parse_errors"],
            "min_quality": lidar_cfg.get("min_quality", 5),
            "min_distance_cm": lidar_cfg.get("min_distance_cm", 15),
            "max_distance_cm": lidar_cfg.get("max_distance_cm", 400)
        }
        return summary

    def close(self) -> None:
        self._running = False
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
        self._teardown_device()

    def _teardown_device(self) -> None:
        if self.lidar is not None:
            try:
                self.lidar.stop()
            except Exception:
                pass
            try:
                self.lidar.stop_motor()
            except Exception:
                pass
            try:
                self.lidar.disconnect()
            except Exception:
                pass
        self.lidar = None
        self.iterator = None
        self.connected = False
        self._log("RPLIDAR closed")
        self._console("[LIDAR] RPLIDAR closed")

    def empty_summary(self) -> Dict[str, Any]:
        invalid = int(self.config.get("lidar", {}).get("invalid_distance_cm", 999))
        return {
            "F": invalid,
            "FL": invalid,
            "FR": invalid,
            "L": invalid,
            "R": invalid,
            "B": invalid,
            "MIN": invalid,
            "C": 0,
            "OK": False,
            "angle_bins": {str(angle): invalid for angle in range(0, 360, 30)},
            "debug": {
                "reason": "not_connected",
                "raw_points": 0,
                "valid_points": 0,
                "quality_filtered": 0,
                "distance_filtered": 0,
                "parse_errors": 0
            }
        }

    def _parse_measure(self, item: Tuple[Any, ...], stats: Dict[str, int]) -> Optional[Tuple[float, float]]:
        lidar_cfg = self.config.get("lidar", {})
        min_quality = float(lidar_cfg.get("min_quality", 5))
        min_cm = float(lidar_cfg.get("min_distance_cm", 15))
        max_cm = float(lidar_cfg.get("max_distance_cm", 400))
        offset = float(lidar_cfg.get("angle_offset_deg", 0))

        try:
            stats["raw_points"] += 1
            if len(item) == 4:
                _, quality, angle_deg, distance_mm = item
            elif len(item) == 3:
                quality, angle_deg, distance_mm = item
            else:
                stats["parse_errors"] += 1
                return None
            if float(quality) < min_quality:
                stats["quality_filtered"] += 1
                return None
            distance_cm = float(distance_mm) / 10.0
            if distance_cm < min_cm or distance_cm > max_cm:
                stats["distance_filtered"] += 1
                return None
            angle = self.normalize_angle(float(angle_deg) + offset)
            return angle, distance_cm
        except Exception:
            stats["parse_errors"] += 1
            return None

    def _sector_value(
        self,
        values: List[Tuple[float, float]],
        sector: Optional[List[float]],
        invalid: int,
        use_min: bool
    ) -> Any:
        if not sector or len(sector) != 2:
            return invalid
        selected = [
            distance
            for angle, distance in values
            if self.angle_in_sector(angle, float(sector[0]), float(sector[1]))
        ]
        if not selected:
            return invalid
        if use_min:
            return round(min(selected), 1)
        return round(statistics.median(selected), 1)

    def _angle_bins(self, values: List[Tuple[float, float]], invalid: int) -> Dict[str, Any]:
        bins: Dict[str, Any] = {str(angle): invalid for angle in range(0, 360, 30)}
        for angle, distance in values:
            bin_angle = int(angle // 30) * 30
            key = str(bin_angle)
            if bins[key] == invalid or distance < bins[key]:
                bins[key] = round(distance, 1)
        return bins

    @staticmethod
    def normalize_angle(angle_deg: float) -> float:
        return angle_deg % 360.0

    @classmethod
    def angle_in_sector(cls, angle_deg: float, start_deg: float, end_deg: float) -> bool:
        angle = cls.normalize_angle(angle_deg)
        start = cls.normalize_angle(start_deg)
        end = cls.normalize_angle(end_deg)
        if start <= end:
            return start <= angle <= end
        return angle >= start or angle <= end

    def _log(self, line: str) -> None:
        if self.state is not None:
            self.state.add_pi_log(line)

    def _log_summary_if_needed(self, summary: Dict[str, Any]) -> None:
        now = time.monotonic()
        if now - self._last_summary_log < 1.0:
            return
        self._last_summary_log = now
        self._console(
            "[LIDAR] Summary "
            f"F={summary.get('F')} FL={summary.get('FL')} FR={summary.get('FR')} "
            f"L={summary.get('L')} R={summary.get('R')} B={summary.get('B')} "
            f"MIN={summary.get('MIN')} C={summary.get('C')} OK={summary.get('OK')}"
        )
        if not summary.get("OK"):
            reason = summary.get("debug", {}).get("reason", "unknown")
            self._console(f"[LIDAR] OK false: {reason}")
