#!/usr/bin/env python3

import math
import os
import tempfile
import unittest

from mine_autonomy.route import (
    GEAR_FORWARD,
    GEAR_REVERSE,
    RouteError,
    load_route,
    route_length,
)


class RouteTest(unittest.TestCase):
    def _write_route(self, contents):
        descriptor, path = tempfile.mkstemp(suffix=".yaml", text=True)
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(contents)
        self.addCleanup(lambda: os.path.exists(path) and os.unlink(path))
        return path

    def test_forward_route_is_resampled_and_stops_at_end(self):
        path = self._write_route(
            """
frame_id: map
spacing_m: 0.5
default_speed_kph: 2.0
waypoints:
  - {x: 0, y: 0}
  - {x: 2, y: 0}
  - {x: 3, y: 1}
"""
        )
        route = load_route(path)
        self.assertEqual(route.frame_id, "map")
        self.assertGreater(len(route.waypoints), 6)
        self.assertEqual(route.waypoints[0].gear, GEAR_FORWARD)
        self.assertTrue(route.waypoints[-1].stop)
        self.assertEqual(route.waypoints[-1].speed_kph, 0.0)
        self.assertGreater(route.waypoints[-2].speed_kph, 0.5)
        self.assertAlmostEqual(route.waypoints[0].yaw, 0.0)
        self.assertGreater(route_length(route.waypoints), 3.0)

    def test_reverse_route_body_yaw_faces_opposite_travel(self):
        path = self._write_route(
            """
default_gear: reverse
waypoints:
  - {x: 0, y: 0}
  - {x: 2, y: 0}
"""
        )
        route = load_route(path)
        self.assertEqual(route.waypoints[0].gear, GEAR_REVERSE)
        self.assertAlmostEqual(abs(route.waypoints[0].yaw), math.pi)

    def test_mixed_gear_route_is_rejected(self):
        path = self._write_route(
            """
waypoints:
  - {x: 0, y: 0, gear: forward}
  - {x: 1, y: 0, gear: reverse}
"""
        )
        with self.assertRaises(RouteError):
            load_route(path)


if __name__ == "__main__":
    unittest.main()
