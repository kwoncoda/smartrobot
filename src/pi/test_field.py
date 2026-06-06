"""Tests for the Field map + LiDAR overlay structure. No hardware required.

Run from src/pi:   py -m unittest test_field
Or directly:       py test_field.py
"""
import json
import sys
import time
import unittest
import urllib.request
from pathlib import Path

BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))

from dashboard_server import ConfigStore, start_dashboard_server, validate_config
from field_map import FieldMap
from lidar_reader import LidarReader
from localization import Localizer
from robot_state import RobotState


def load_config():
    return json.loads((BASE / "config.json").read_text(encoding="utf-8"))


class FakeLidar:
    """Stand-in for LidarReader.get_latest_points()."""

    def __init__(self, points, stale):
        self._points = points
        self._stale = stale
        self.calls = 0

    def get_latest_points(self, stale_after_sec=1.5):
        self.calls += 1
        if self._stale:
            return {"points": [], "count": 0, "stale": True, "age_sec": 9.9}
        return {
            "points": list(self._points),
            "count": len(self._points),
            "stale": False,
            "age_sec": 0.1,
        }


class StalePointsTest(unittest.TestCase):
    def test_get_latest_points_empty_when_stale(self):
        reader = LidarReader(load_config(), state=None)
        reader._store_points([(0.0, 100.0), (90.0, 150.0)])
        fresh = reader.get_latest_points(stale_after_sec=1.5)
        self.assertFalse(fresh["stale"])
        self.assertEqual(fresh["count"], 2)
        self.assertEqual(len(fresh["points"]), 2)
        # Age the cache past the stale window -> no points must be surfaced.
        with reader._summary_lock:
            reader._latest_points_monotonic = time.monotonic() - 5.0
        stale = reader.get_latest_points(stale_after_sec=1.5)
        self.assertTrue(stale["stale"])
        self.assertEqual(stale["points"], [])
        self.assertEqual(stale["count"], 0)

    def test_clear_points_resets_cache(self):
        reader = LidarReader(load_config(), state=None)
        reader._store_points([(0.0, 100.0)])
        reader._clear_points()
        out = reader.get_latest_points()
        self.assertTrue(out["stale"])
        self.assertEqual(out["points"], [])


class WallSegmentsTest(unittest.TestCase):
    def _field_map(self):
        config_store = ConfigStore(BASE / "config.json", load_config())
        return FieldMap(BASE / "field_map.json", config_store.get)

    def test_only_physical_usable_walls(self):
        fm = self._field_map()
        segs = fm.wall_segments()
        self.assertGreaterEqual(len(segs), 1)
        for seg in segs:
            self.assertNotEqual(seg.get("usable_for_localization"), False)
        geom = fm.geometry()
        # Floor lines and display zones are never a localization target.
        for floor in geom.get("floor_lines", []):
            self.assertFalse(floor.get("usable_for_localization", False))
        for zone in geom.get("zones", []):
            self.assertFalse(zone.get("usable_for_localization", False))
        # Segments = usable outer walls + 4 edges per usable structure block.
        usable_walls = [w for w in geom.get("walls", []) if w.get("usable_for_localization", True)]
        usable_structs = [s for s in geom.get("structures", []) if s.get("usable_for_localization", True)]
        self.assertEqual(len(segs), len(usable_walls) + 4 * len(usable_structs))

    def test_filter_excludes_unusable(self):
        fm = self._field_map()
        fm.geometry = lambda: {
            "walls": [
                {"x1_mm": 0, "y1_mm": 0, "x2_mm": 1, "y2_mm": 0, "usable_for_localization": True},
                {"x1_mm": 0, "y1_mm": 0, "x2_mm": 2, "y2_mm": 0, "usable_for_localization": False},
            ],
            "structures": [
                {"id": "s1", "x_mm": 0, "y_mm": 0, "w_mm": 100, "h_mm": 100, "usable_for_localization": True},
                {"id": "s2", "x_mm": 0, "y_mm": 0, "w_mm": 100, "h_mm": 100, "usable_for_localization": False},
            ],
        }
        segs = fm.wall_segments()
        # 1 usable outer wall + 4 edges of 1 usable structure block.
        self.assertEqual(len(segs), 1 + 4)
        self.assertIn("structure_edge", {s.get("kind") for s in segs})

    def test_structures_present_and_usable(self):
        fm = self._field_map()
        geom = fm.geometry()
        self.assertGreaterEqual(len(geom.get("structures", [])), 1)
        for s in geom["structures"]:
            self.assertTrue(s.get("usable_for_localization"))
            self.assertEqual(s.get("kind"), "wall")
        for z in geom.get("zones", []):
            self.assertEqual(z.get("kind"), "label")


class LocalizerFlowTest(unittest.TestCase):
    def _localizer(self):
        config_store = ConfigStore(BASE / "config.json", load_config())
        fm = FieldMap(BASE / "field_map.json", config_store.get)
        return Localizer(fm, config_store.get)

    def test_update_called_on_fresh_only(self):
        loc = self._localizer()
        loc._lidar = FakeLidar([[0, 100], [90, 150]], stale=False)
        self.assertTrue(loc.poll_once())
        self.assertEqual(loc.stats()["updates"], 1)
        self.assertEqual(loc.stats()["skips"], 0)

    def test_update_skipped_on_stale(self):
        loc = self._localizer()
        loc._lidar = FakeLidar([], stale=True)
        self.assertFalse(loc.poll_once())
        self.assertEqual(loc.stats()["updates"], 0)
        self.assertEqual(loc.stats()["skips"], 1)

    def test_current_pose_is_known_start(self):
        loc = self._localizer()
        pose = loc.current_pose()
        self.assertEqual(pose["x_mm"], 3150.0)
        self.assertEqual(pose["y_mm"], 250.0)
        self.assertEqual(pose["theta_deg"], 90.0)
        self.assertEqual(pose["confidence"], "KNOWN")


class ApiFieldStateTest(unittest.TestCase):
    def _serve(self, lidar, port):
        config_store = ConfigStore(BASE / "config.json", load_config())
        state = RobotState()
        fm = FieldMap(BASE / "field_map.json", config_store.get)
        loc = Localizer(fm, config_store.get)
        server = start_dashboard_server(
            "127.0.0.1", port, BASE / "static", state, config_store, None, lidar, fm, loc
        )
        time.sleep(0.25)
        return server

    def _get(self, port, path):
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=3) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def test_state_points_empty_when_stale(self):
        server = self._serve(FakeLidar([], stale=True), 8771)
        try:
            s = self._get(8771, "/api/field/state")
            self.assertTrue(s["scan"]["stale"])
            self.assertEqual(s["scan"]["points"], [])
            self.assertEqual(s["scan"]["count"], 0)
            self.assertFalse(s["scan"]["ok"])
        finally:
            server.shutdown()
            server.server_close()

    def test_state_points_present_when_fresh(self):
        server = self._serve(FakeLidar([[0, 100], [90, 150]], stale=False), 8772)
        try:
            s = self._get(8772, "/api/field/state")
            self.assertFalse(s["scan"]["stale"])
            self.assertEqual(s["scan"]["count"], 2)
            self.assertEqual(len(s["scan"]["points"]), 2)
            self.assertTrue(s["scan"]["ok"])
            m = self._get(8772, "/api/field/map")
            self.assertEqual(m["field"]["size_x_mm"], 3400)
            self.assertNotIn("lines", m)  # renamed to floor_lines
            self.assertIn("floor_lines", m)
            self.assertIn("structures", m)
        finally:
            server.shutdown()
            server.server_close()


class RegressionTest(unittest.TestCase):
    def test_config_still_valid(self):
        self.assertEqual(validate_config(load_config()), [])

    def test_dashboard_commands_intact(self):
        import dashboard_server as ds
        for cmd in ("STOP", "DRIVE_TEST", "TURN_LEFT", "TURN_RIGHT",
                    "LIFT_UP", "LIFT_DOWN", "QR_SCAN", "BUZZER", "REQ_SENSOR"):
            self.assertIn(cmd, ds.ALL_COMMANDS)

    def test_lidar_summary_path_intact(self):
        reader = LidarReader(load_config(), state=None)
        summary = reader.summarize([(0.0, 50.0), (90.0, 80.0)])
        self.assertIn("angle_bins", summary)
        self.assertIn("OK", summary)


if __name__ == "__main__":
    unittest.main(verbosity=2)
