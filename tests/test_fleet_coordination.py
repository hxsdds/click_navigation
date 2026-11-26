import importlib.util
from pathlib import Path
import sys
import tempfile
import time
import unittest


ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src/uav_dog_nav2/scripts"), str(ROOT / "scripts")]
from fleet_coordination import (ADMISSION_BATCH_NS, FlightReservation, ReservationBusy, Reservations,
                                corridors_conflict, reserved_separation, timed_gap)


X = [[-3., 0., 3.], [3., 0., 3.]]
Y = [[0., -3., 3.], [0., 3., 3.]]
Z = [[10., 0., 2.], [10., 0., 5.]]


class GeometryTests(unittest.TestCase):
    def test_prefix_comes_from_current_leg_and_keeps_a_tail_through_corners(self):
        progress = FlightReservation([[0., 0., 0.], [0., 0., 3.], [5., 0., 3.], [5., 5., 3.]])
        self.assertIsNone(progress.passed_prefix([5., 2., 3.], 1))
        cut, remaining = progress.passed_prefix([5., .5, 3.], 2)
        self.assertAlmostEqual(cut, 7.3)
        self.assertAlmostEqual(remaining[0][0], 4.3)
        self.assertEqual(remaining[1:], [[5., 0., 3.], [5., 5., 3.]])
        progress.released_m = cut
        self.assertIsNone(progress.passed_prefix([5., .7, 3.], 2))
        self.assertIsNone(progress.passed_prefix([4., 0., 3.], 1))

    def test_covers_segment_interior_takeoff_and_air_ground_altitude(self):
        self.assertTrue(corridors_conflict(X, Y, 2.))
        ground = [[0., -3., .5], [0., 3., .5]]
        self.assertFalse(corridors_conflict(X, ground, reserved_separation("dog", "uav1")))
        self.assertTrue(corridors_conflict([[0., 0., 0.], [0., 0., 3.]], ground, 1.7))
        self.assertFalse(corridors_conflict(X, Z, 2.))
        self.assertFalse(corridors_conflict(X, [[4.99, 0., 3.]], 1.9))

    def test_timed_distance_checks_between_samples_and_aligns_peer_stamp(self):
        a = [[0., -2., 0., 3.], [2., 2., 0., 3.]]
        b = [[0., 0., -2., 3.], [2., 0., 2., 3.]]
        self.assertAlmostEqual(timed_gap(a, b, 0.), 0.)
        self.assertGreater(timed_gap(a, b, 1.), 1.4)
        self.assertEqual(timed_gap(a, b, 3.), float("inf"))


@unittest.skipUnless(importlib.util.find_spec("fcntl"), "reservation ledger uses flock under WSL")
class ReservationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "ledger.json"
        self.first = Reservations(self.path, "uav1", "session-1")
        self.second = Reservations(self.path, "uav2", "session-2")
        self.third = Reservations(self.path, "uav3", "session-3")
        self.now = ADMISSION_BATCH_NS + 100
        self.later = self.now + ADMISSION_BATCH_NS * 2

    def test_crossing_waits_but_disjoint_task_can_run(self):
        self.first.register("first", X, False, now_ns=self.now)
        self.second.register("second", Y, False, now_ns=self.now + 10)
        self.third.register("third", Z, False, now_ns=self.now + 20)
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (False, ["uav1"]))
        self.assertEqual(self.first.admit("first", {}, now_ns=self.later), (True, []))
        self.assertEqual(self.third.admit("third", {}, now_ns=self.later), (True, []))
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (False, ["uav1"]))
        self.first.finish("first", confirmed=True)
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (True, []))

    def test_confirmed_prefix_unblocks_crossing_before_owner_finishes(self):
        route = [X[0], [12., 0., 3.]]
        self.first.register("first", route, False, now_ns=self.now)
        self.second.register("second", Y, False, now_ns=self.now + 10)
        self.assertEqual(self.first.admit("first", {}, now_ns=self.later), (True, []))
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (False, ["uav1"]))
        _, remaining = FlightReservation(route).passed_prefix([4., 0., 3.], 0)
        self.assertTrue(self.first.replace("first", remaining))
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (True, []))
        self.assertFalse(self.first.replace("first", route))

    def test_takeoff_priority_breaks_same_batch_tie_and_replacement_is_atomic(self):
        self.first.register("first", X, False, now_ns=self.now)
        self.second.register("second", Y, True, now_ns=self.now + 10)
        self.assertEqual(self.first.admit("first", {}, now_ns=self.later), (False, ["uav2"]))
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (True, []))
        self.third.register("third", Z, False, now_ns=self.now)
        self.assertEqual(self.third.admit("third", {}, now_ns=self.later), (True, []))
        self.assertFalse(self.third.replace("third", X))
        self.assertTrue(self.third.replace("third", [[11., 0., 2.], [11., 0., 5.]]))

    def test_unconfirmed_stop_keeps_corridor_and_stale_process_cannot_release(self):
        self.first.register("first", X, False, now_ns=self.now)
        self.first.admit("first", {}, now_ns=self.later)
        self.first.finish("first", confirmed=False)
        with self.assertRaises(ValueError):
            Reservations(self.path, "uav1", "different").finish("first", confirmed=True)
        self.second.register("second", Y, False, now_ns=self.now)
        self.assertEqual(self.second.admit("second", {}, now_ns=self.later), (False, ["uav1"]))

    def test_idle_robot_occupancy_blocks_admission(self):
        self.first.register("first", X, False, now_ns=self.now)
        self.assertEqual(self.first.admit("first", {"uav2": [0., 0., 3.]}, now_ns=self.later),
                         (False, ["uav2"]))

    def test_ledger_contention_cannot_block_a_control_loop_indefinitely(self):
        import fcntl

        self.first.register("first", X, False, now_ns=self.now)
        with self.path.with_suffix(".lock").open("a") as owner:
            fcntl.flock(owner, fcntl.LOCK_EX)
            start = time.monotonic()
            with self.assertRaises(ReservationBusy):
                self.first.admit("first", {}, now_ns=self.later)
            self.assertLess(time.monotonic() - start, 1.)
        self.assertEqual(self.first.admit("first", {}, now_ns=self.later), (True, []))


if __name__ == "__main__":
    unittest.main()
