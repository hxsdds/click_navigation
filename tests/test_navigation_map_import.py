from copy import deepcopy
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
from import_navigation_map import export_pcd, geometry_gate, validate_world
from navigation_map_runtime import DEFAULT_SITES, validate_sites
from click_nav_core import SHAPE


class NavigationMapImportTests(unittest.TestCase):
    def test_workshop_world_and_sites_are_supported(self):
        self.assertEqual(validate_world(ROOT / "worlds/workshop_b.sdf"), "workshop_b")
        validate_sites(DEFAULT_SITES)

    def test_overlapping_spawn_names_both_robots(self):
        sites = deepcopy(DEFAULT_SITES)
        sites["uav1"]["spawn"] = sites["dog"]["spawn"][:2]
        with self.assertRaisesRegex(ValueError, "dog and uav1"):
            validate_sites(sites)

    def test_export_leaves_out_interior_and_unknown_cells(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            grid = np.zeros(SHAPE, dtype=np.uint8)
            grid[2:5, 2:5, 2:5] = 2
            grid[5, 5, 5] = 1
            grid.tofile(folder / "grid.bin")
            self.assertEqual(export_pcd(folder / "grid.bin", folder / "occupied.pcd"), 26)
            header, points = (folder / "occupied.pcd").read_text().split("DATA ascii\n")
            self.assertIn("POINTS 26", header)
            self.assertEqual(len(points.splitlines()), 26)

    def test_release_gate_rejects_unsafe_white_cells(self):
        with self.assertRaisesRegex(ValueError, "full-map geometry comparison"):
            geometry_gate(
                {"results": {"dog_ground": {"dangerous_white_centres": 1,
                                            "iou_pct": 99, "extra_blocked_pct_of_reference": 1}}},
                {"results": {}},
            )
