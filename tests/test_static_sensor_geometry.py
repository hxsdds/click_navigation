from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/uav_dog_nav2/scripts"), str(ROOT / "scripts")]
from static_sensor_geometry import StaticSensorGeometry
from click_nav_core import GridMap, resolve_navigation_grid
from dynamic_navigation import ObstacleLayer, route_conflicts


class StaticSensorGeometryTests(unittest.TestCase):
    def test_box_and_cylinder_match_only_first_surface(self):
        with tempfile.TemporaryDirectory() as directory:
            world = Path(directory) / "fixture.world"
            world.write_text("""
                <sdf version="1.9"><world name="fixture">
                  <model name="wall"><static>true</static><pose>6 0 2 0 0 0</pose>
                    <link name="body"><collision name="wall">
                      <geometry><box><size>2 4 4</size></box></geometry>
                    </collision></link>
                  </model>
                  <model name="column"><static>true</static><pose>3 0 2 0 0 0</pose>
                    <link name="body"><collision name="column">
                      <geometry><cylinder><radius>0.5</radius><length>2</length></cylinder></geometry>
                    </collision></link>
                  </model>
                </world></sdf>""", encoding="utf-8")
            geometry = StaticSensorGeometry(world, .05)
            endpoints = np.array([[2.5, 0., 2.], [2.38, 0., 2.], [5., 0., 2.],
                                  [5., 1.5, 2.], [4.85, 1.5, 2.], [5., 4., 2.]])
            self.assertEqual(geometry.matches([0., 0., 2.], endpoints).tolist(),
                             [True, False, False, True, False, False])

    def test_factory_world_loads_validated_static_shapes(self):
        geometry = StaticSensorGeometry(ROOT / "worlds/chemical_plant_v4.world", .05)
        self.assertEqual(len(geometry.shapes), 52)
        result = geometry.matches([0., 0., 1.], np.array([[0., 0., 0.], [0., 0., .15]]))
        self.assertEqual(result.tolist(), [True, False])

    def test_v3_retains_obstacle_in_wall_neighbourhood_for_both_platforms(self):
        path, metadata = resolve_navigation_grid(
            ROOT, "maps/chemical_plant_v4_worldalign_v3_20261116_known_0p3.bin"
        )
        geometry = StaticSensorGeometry(ROOT / metadata["world"], .05)
        for platform, height, route_y in (("dog", .45, -9.45), ("drone", 1.65, -9.35)):
            with self.subTest(platform=platform):
                grid = GridMap(path, platform)
                layer = ObstacleLayer(grid, "sensor", static_geometry=geometry)
                legacy = ObstacleLayer(grid, "sensor")
                origin = [-4., -7., height]
                points = [[-4., -10.38, height], [-4., -10.12, height]]
                self.assertEqual(legacy.sensor_cells(points, origin, []), ())
                self.assertEqual(layer.sensor_cells(points[:1], origin, [], sensor_origin=origin), ())
                cells = layer.sensor_cells(points, origin, [], sensor_origin=origin)
                self.assertEqual(len(cells), 1)
                layer.commit_sensor(cells, 1, 10.)
                planned_position = [-4., route_y, height]
                self.assertTrue(grid.safe(planned_position))
                self.assertTrue(route_conflicts([planned_position], layer.obstacles(10.), grid.radius))
