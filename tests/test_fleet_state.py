import copy
import json
from pathlib import Path
import sys
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/uav_dog_nav2/scripts"), str(ROOT / "scripts")]
from click_nav_core import GridMap, ORIGIN
from fleet_state import PeerState, obstacle_summary, trajectory_preview


class FleetStateTests(unittest.TestCase):
    def setUp(self):
        self.peer = PeerState("uav1", "map-v3")
        self.wall_ns = 10**12
        pose = [0., 0., 2.]
        self.packet = {
            "version": 1, "robot_id": "uav1", "platform": "drone", "map_id": "map-v3",
            "frame_id": "map", "session_id": "session-a", "seq": 2, "sim_stamp_ns": 1,
            "sent_ns": self.wall_ns, "pose": pose, "velocity": [0., 0., 0.], "state": "idle",
            "task_id": None, "mode": {"arming_state": 1, "nav_state": 4},
            "trajectory": trajectory_preview(pose, [], .6, .4),
            "obstacles": [{"source": "robot_body", "center": pose, "radius_m": .65}],
        }

    def deliver(self, now=10., **changes):
        self.peer.receive(json.dumps(self.packet | changes), self.wall_ns, now)

    def test_delay_shortens_freshness_and_stale_payload_is_hidden(self):
        self.deliver(sent_ns=self.wall_ns - 400_000_000)
        self.assertEqual(self.peer.snapshot(10.)["last_receive_age_s"], .4)
        self.assertTrue(self.peer.fresh(11.09))
        self.assertEqual(self.peer.snapshot(11.11)["status"], "stale")
        self.assertIsNone(self.peer.snapshot(11.11)["packet"])

    def test_bad_packets_do_not_renew_freshness(self):
        self.deliver(sent_ns=self.wall_ns - 10_000_000)
        self.deliver(now=11., sent_ns=self.wall_ns - 2_000_000_000, seq=4)
        self.deliver(now=11., seq=1)
        self.deliver(now=11., seq=3, map_id="other-map")
        self.deliver(now=11., seq=3, sent_ns=self.wall_ns + 200_000_000)
        self.assertEqual(self.peer.rejected, dict(invalid=1, stale=2, out_of_order=1))
        self.assertEqual(self.peer.accepted, 1)
        self.assertFalse(self.peer.fresh(11.5))

    def test_new_process_can_restart_sequence_with_newer_source_time(self):
        self.deliver(sent_ns=self.wall_ns - 100_000_000)
        self.deliver(seq=1, session_id="session-b")
        self.deliver(seq=3, sent_ns=self.wall_ns - 10_000_000)
        self.assertEqual(self.peer.packet["session_id"], "session-b")
        self.assertEqual(self.peer.rejected["out_of_order"], 1)

    def test_resending_pose_does_not_refresh_capture_time(self):
        captured = self.wall_ns - 800_000_000
        self.deliver(sent_ns=self.wall_ns - 20_000_000, sampled_ns=captured)
        self.wall_ns += 100_000_000
        self.deliver(now=10.1, seq=3, sent_ns=self.wall_ns, sampled_ns=captured)
        self.assertEqual(self.peer.rejected["stale"], 0)
        self.assertFalse(self.peer.fresh(10.700001))

    def test_rejects_non_finite_or_malformed_trajectory_and_obstacles(self):
        self.deliver(velocity=[0., float("nan"), 0.])
        path = copy.deepcopy(self.packet["trajectory"])
        path[1][0] = -1.
        self.deliver(trajectory=path)
        self.deliver(obstacles=[{"source": "static_map", "center": [0., 0., 2.], "radius_m": .65}])
        self.assertEqual(self.peer.rejected["invalid"], 3)
        self.assertEqual(self.peer.snapshot(10.)["status"], "missing")

    def test_preview_samples_route_and_bounds_total_and_vertical_speed(self):
        path = trajectory_preview([0., 0., 0.], [[0., 0., .4], [.6, 0., .4]], .6, .4)
        self.assertEqual([point[0] for point in path], [0., .5, 1., 1.5, 2., 2.5, 3.])
        self.assertEqual(path[1], [.5, 0., 0., .2])
        self.assertEqual(path[4:], [[t, .6, 0., .4] for t in (2., 2.5, 3.)])

    def test_summary_uses_local_occupancy_and_preserves_obstacle_sources(self):
        grid = object.__new__(GridMap)
        grid.platform = "dog"
        grid.states = np.ones((20, 20, 20), dtype=np.uint8)
        grid.ground_states = np.ones((20, 20), dtype=np.uint8)
        grid.ground_states[4, 5] = 2
        grid.ground_states[19, 19] = 2
        point = (ORIGIN + [1.35, 1.35, .35]).tolist()
        obstacles = obstacle_summary(grid, point)
        self.assertEqual([obstacle["source"] for obstacle in obstacles], ["robot_body", "static_map"])
        self.assertEqual(obstacles[0]["center"], point)
        np.testing.assert_allclose(obstacles[1]["center"], ORIGIN + [1.35, 1.65, .45])


if __name__ == "__main__":
    unittest.main()
