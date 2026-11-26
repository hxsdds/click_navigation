import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/uav_dog_nav2/scripts"), str(ROOT / "scripts")]
from click_nav_core import CELL, ORIGIN
from dynamic_navigation import ObstacleLayer, corridor, latest_pose_at, route_conflicts, scan_points, sensor_points_in_map


def center(index):
    return (ORIGIN + (np.asarray(index) + .5) * CELL).tolist()


class DynamicNavigationTests(unittest.TestCase):
    def test_short_corridor_clips_arc_length_and_preserves_3d_separation(self):
        result = corridor([[0, 0, 2], [1, 0, 2], [1, 4, 2]], 2)
        self.assertEqual(result, [[0, 0, 2], [1, 0, 2], [1., 1., 2.]])
        self.assertTrue(route_conflicts(result, [([1., .5, 2.], .2)], .5))
        self.assertFalse(route_conflicts(result, [([1., .5, 3.], .2)], .5))
        self.assertFalse(route_conflicts(result, [([1., 2.5, 2.], .2)], .5))
        self.assertTrue(route_conflicts([[0., 0., 2.]], [([0., 0., 2.], .2)], .5))

    def test_scan_filters_non_hits_and_rotates_mount_into_map(self):
        msg = SimpleNamespace(ranges=[1., float("nan"), float("inf"), .1],
                              range_min=.35, range_max=15., angle_min=0., angle_increment=.5)
        scan = scan_points(msg)
        self.assertEqual(scan.tolist(), [[1., 0., 0.]])
        points = sensor_points_in_map(scan, [3., 1., .5],
                                      [0., 0., math.sqrt(.5), math.sqrt(.5)], [.3, 0., .1])
        np.testing.assert_allclose(points, [[3., 2.3, .6]])
        self.assertIsNone(latest_pose_at([(1, "pose")], 200_000_001))
        self.assertEqual(latest_pose_at([(1, "pose")], 20_000_001), ("pose",))

    def test_sensor_layer_rejects_wall_floor_and_peer_returns_and_expires_cells(self):
        states = np.ones((25, 25, 14), dtype=np.uint8)
        states[12, 9, 7] = 2
        grid = SimpleNamespace(platform="drone", states=states)
        layer = ObstacleLayer(grid, "sensor")
        hit = center([10, 15, 7])
        points = [center([11, 9, 7]), center([12, 15, 0]), center([10, 9, 7]), hit]
        layer.update_sensor(points, center([5, 9, 7]), [center([10, 9, 7])], 1, 10.)
        self.assertEqual([point for point, _ in layer.obstacles(10.5)], [hit])
        self.assertEqual([point for point, _ in layer.obstacles(10.7)], [hit])
        layer.update_sensor([], center([5, 9, 7]), [], 2, 10.7)
        self.assertEqual(layer.obstacles(10.7), [])
        layer.update_sensor([hit], center([5, 9, 7]), [], 1, 10.9)
        self.assertEqual(layer.frames, 2)
        self.assertFalse(layer.fresh(12.21))

    def test_truth_layer_projects_only_near_ground_geometry_for_go2(self):
        layer = ObstacleLayer(SimpleNamespace(platform="dog"), "truth")
        layer.update_truth([2., 3., 2.5], 1, 10.)
        self.assertEqual(layer.obstacles(10.1), [])
        layer.update_truth([2., 3., .4], 2, 10.2)
        self.assertEqual(layer.obstacles(10.5)[0][0], [2., 3., .45])
        self.assertEqual(layer.obstacles(12.), [])


if __name__ == "__main__":
    unittest.main()
