from pathlib import Path
import json
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from import_navigation_map import normalized_scene


SOURCE = b"""<sdf version="1.9"><world name="workshop">
<model name="ground"><static>true</static><link name="link">
<collision name="floor"><geometry><box><size>30 30 0.2</size></box></geometry></collision>
<visual name="floor"><geometry><box><size>30 30 0.2</size></box></geometry>
<material><script><uri>file://media/materials/scripts/gazebo.material</uri>
<name>Gazebo/DarkGrey</name></script></material></visual></link></model>
<model name="roof"><static>true</static><link name="link">
<visual name="pane"><transparency>0.62</transparency>
<material><script><uri>file://media/materials/scripts/gazebo.material</uri>
<name>Gazebo/Glass</name></script><ambient>0.2 0.3 0.4 1</ambient></material>
</visual></link></model>
</world></sdf>"""


class GazeboMaterialTests(unittest.TestCase):
    def test_import_translates_legacy_material_and_preserves_explicit_fields(self):
        normalized, changes = normalized_scene(SOURCE, {})
        self.assertEqual(changes["legacy_materials_converted"], 2)
        world = ET.fromstring(normalized).find("world")
        floor = world.find("model[@name='ground']/link/visual")
        roof = world.find("model[@name='roof']/link/visual")
        self.assertIsNone(floor.find("material/script"))
        self.assertEqual(floor.findtext("material/diffuse"), ".175 .175 .175 1")
        self.assertEqual(roof.findtext("transparency"), "0.62")
        self.assertEqual(roof.findtext("material/ambient"), "0.2 0.3 0.4 1")

    def test_runtime_repairs_an_existing_bundle_without_rewriting_it(self):
        original = ET.fromstring(SOURCE)
        for material in original.iter("material"):
            material.clear()
        old_bundle = ET.tostring(original)
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            source, bundle, runtime = (folder / name for name in ("source.sdf", "scene.sdf", "runtime.world"))
            source.write_bytes(SOURCE)
            bundle.write_bytes(old_bundle)
            subprocess.run([sys.executable, "-B", str(ROOT / "scripts/prepare_click_world.py"),
                            str(bundle), str(runtime), "--material-source", str(source)], check=True)
            self.assertEqual(bundle.read_bytes(), old_bundle)
            world = ET.parse(runtime).getroot().find("world")
            self.assertEqual(world.findtext("model[@name='ground']/link/visual/material/diffuse"), ".175 .175 .175 1")
            report = json.loads(runtime.with_suffix(".manifest.json").read_text())
            self.assertEqual(report["legacy_materials_converted"], 2)
            self.assertTrue(report["canonical_geometry_unchanged"])
