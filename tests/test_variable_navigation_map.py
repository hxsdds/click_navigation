import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from xml.etree import ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from import_navigation_map import export_pcd, normalized_scene
from click_nav_core import GridMap, grid_geometry
from dynamic_navigation import ObstacleLayer
from resolve_local_world_models import inline_world_models


class VariableMapTests(unittest.TestCase):
    def test_resolve_local_model_and_apply_its_instance_pose(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            model = root / "tank"
            model.mkdir()
            (model / "model.sdf").write_text(
                '<sdf version="1.9"><model name="tank"><static>false</static>'
                '<pose>1 2 3 0 0 0</pose><link name="link"/></model></sdf>'
            )
            world = b'<sdf><world name="yard"><include><uri>model://tank</uri><name>tank_2</name><static>true</static><pose>45 55 0 0 0 0</pose></include></world></sdf>'
            expanded, provenance = inline_world_models(world, [root])
            instance = ET.fromstring(expanded).find("world/model")
            self.assertEqual(instance.get("name"), "tank_2")
            self.assertEqual(instance.findtext("pose"), "45 55 0 0 0 0")
            self.assertEqual(instance.findtext("static"), "true")
            self.assertIn("model://tank", provenance)
            with self.assertRaisesRegex(ValueError, "unsupported local model URI"):
                inline_world_models(world.replace(b"model://tank", b"https://example.test/tank"), [root])

    def test_shifted_origin_covers_planning_view_and_sensor_cells(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            known = root / "example_known_0p3.bin"
            metadata = {"grid_contract": 2, "cell_m": .3, "origin": [70.5, 60., 0.],
                        "shape": [24, 28, 44]}
            (root / "example_metadata.json").write_text(json.dumps(metadata))
            states = np.ones(metadata["shape"], dtype=np.uint8)
            states[0, 0, 4] = 2
            states.tofile(known)
            grid = GridMap(known, "drone")
            self.assertEqual(grid.index([72., 62.1, 2.55]), (5, 7, 8))
            first, last = [73., 64., 2.7], [75., 65., 2.7]
            self.assertEqual(grid.plan(first, last), [first, last])
            self.assertEqual(grid.view(2.7)["origin"], metadata["origin"])
            self.assertEqual(grid.height_limits, (1.2, 11.7))
            layer = ObstacleLayer(grid, "sensor")
            hit = [74.55, 64.05, 2.55]
            cells = layer.sensor_cells([hit], [73., 64., 2.55], [])
            self.assertEqual(cells, ((13, 13, 8),))
            layer.commit_sensor(cells, 1, 1.)
            np.testing.assert_allclose(layer.obstacles(1.)[0][0], hit)
            self.assertEqual(export_pcd(known, root / "out.pcd", origin=grid.origin, shape=grid.shape), 1)
            self.assertIn("70.650 60.150 1.350", (root / "out.pcd").read_text())

    def test_layout_contract_rejects_unbounded_allocation(self):
        with self.assertRaisesRegex(ValueError, "16 million"):
            grid_geometry({"grid_contract": 2, "cell_m": .3, "origin": [0., 0., 0.],
                           "shape": [10000, 10000, 36]})

    def test_only_explicit_visual_only_models_can_be_omitted(self):
        source = b"""<sdf version="1.9"><world name="fixture">
          <model name="marker"><static>true</static><link name="link"><visual name="mark"/></link></model>
          <model name="wall"><static>true</static><link name="link"><collision name="wall"/></link></model>
        </world></sdf>"""
        scene, changes = normalized_scene(source, {"drop_visual_models": ["marker"]})
        self.assertEqual([model.get("name") for model in ET.fromstring(scene).findall("world/model")], ["wall"])
        self.assertEqual(changes["omitted_visual_only_models"], ["marker"])
        with self.assertRaisesRegex(ValueError, "wall"):
            normalized_scene(source, {"drop_visual_models": ["wall"]})

    def test_runtime_adds_sensor_reference_without_moving_the_scene(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source, runtime = root / "source.sdf", root / "runtime.world"
            source.write_text('<sdf version="1.9"><world name="flat">'
                              '<wind><linear_velocity>2.83 2.83 0</linear_velocity></wind>'
                              '<model name="wall"><pose>42 35 2 0 0 0</pose></model>'
                              '</world></sdf>')
            subprocess.run([sys.executable, "-B", str(ROOT / "scripts/prepare_click_world.py"),
                            str(source), str(runtime)], check=True)
            world = ET.parse(runtime).getroot().find("world")
            self.assertEqual(world.findtext("spherical_coordinates/world_frame_orientation"), "ENU")
            self.assertEqual(world.findtext("model/pose"), "42 35 2 0 0 0")
            self.assertEqual(world.findtext("wind/linear_velocity"), "2.83 2.83 0")
            self.assertIsNone(ET.parse(source).getroot().find("world/spherical_coordinates"))
            self.assertTrue(json.loads(runtime.with_suffix(".manifest.json").read_text())["canonical_geometry_unchanged"])
            subprocess.run([sys.executable, "-B", str(ROOT / "scripts/prepare_click_world.py"),
                            str(source), str(runtime), "--calm-wind"], check=True)
            self.assertIsNone(ET.parse(runtime).getroot().find("world/wind"))
            self.assertEqual(json.loads(runtime.with_suffix(".manifest.json").read_text())["wind_policy"], "calm")
