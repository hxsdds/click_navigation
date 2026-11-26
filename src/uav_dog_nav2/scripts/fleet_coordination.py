"""Same-host fleet reservations and synchronized trajectory checks."""

from bisect import bisect_right
import json
import math
import os
from pathlib import Path
import time

import numpy as np

from click_nav_core import segment_distance


ADMISSION_BATCH_NS = 400_000_000
QUEUE_LIMIT_S = 240.
GUARD_HOLD_LIMIT_S = 12.
TRACKING_LIMIT_M = .31
RELEASE_TAIL_M = 1.2
RELEASE_STEP_M = .5


class ReservationBusy(ValueError):
    """The shared ledger is temporarily unavailable."""


def body_radius(robot):
    return .35 if robot == "dog" else .65


def reserved_separation(a, b):
    return body_radius(a) + body_radius(b) + .70


def _segments(path):
    return list(zip(path, path[1:] or path))


def _segment_gap(a, b, c, d):
    # Closest points on two bounded segments are either internal to both
    # infinite lines or include at least one endpoint.
    gap = min(segment_distance(a, c, d), segment_distance(b, c, d),
              segment_distance(c, a, b), segment_distance(d, a, b))
    a, b, c, d = (np.asarray(p, dtype=float) for p in (a, b, c, d))
    u, v, w = b - a, d - c, a - c
    uu, uv, vv, uw, vw = u @ u, u @ v, v @ v, u @ w, v @ w
    determinant = uu * vv - uv * uv
    if determinant > 1e-12:
        s = (uv * vw - vv * uw) / determinant
        t = (uu * vw - uv * uw) / determinant
        if 0 <= s <= 1 and 0 <= t <= 1:
            gap = min(gap, float(np.linalg.norm(w + s * u - t * v)))
    return gap


def corridors_conflict(first, second, clearance):
    a, b = np.asarray(first), np.asarray(second)
    axis_gaps = np.maximum(a.min(axis=0) - b.max(axis=0), b.min(axis=0) - a.max(axis=0))
    if np.linalg.norm(np.maximum(0., axis_gaps)) >= clearance:
        return False
    for p, q in _segments(first):
        for r, s in _segments(second):
            if _segment_gap(p, q, r, s) < clearance:
                return True
    return False


def timed_gap(own, peer, peer_age_s):
    """Minimum relative distance over the overlapping portions of two previews."""
    age = max(0., peer_age_s)
    a, b = np.asarray(own, dtype=float), np.asarray(peer, dtype=float)
    b[:, 0] -= age
    end = min(a[-1, 0], b[-1, 0])
    if end <= 0:
        return math.inf
    knots = sorted({0., end, *(t for t in a[:, 0] if 0 < t < end), *(t for t in b[:, 0] if 0 < t < end)})
    relative = np.column_stack([np.interp(knots, a[:, 0], a[:, i]) - np.interp(knots, b[:, 0], b[:, i])
                                for i in (1, 2, 3)])
    return min(segment_distance([0., 0., 0.], start, finish) for start, finish in zip(relative, relative[1:]))


class FlightReservation:
    """Find a suffix of the approved route using truth on the commanded leg."""

    def __init__(self, route, segment_offset=0):
        self.route = np.asarray(route, dtype=float)
        self.segment_offset = segment_offset
        self.lengths = np.linalg.norm(np.diff(self.route, axis=0), axis=1)
        self.distances = [0., *np.cumsum(self.lengths)]
        self.released_m = 0.

    def passed_prefix(self, point, waypoint_index):
        segment = self.segment_offset + waypoint_index
        start, end = self.route[segment:segment + 2]
        length = self.lengths[segment]
        if length < 1e-9 or segment_distance(point, start, end) > TRACKING_LIMIT_M:
            return None
        projected = float(np.dot(np.asarray(point) - start, end - start)) / length
        progress_m = self.distances[segment] + min(length, max(0., projected))
        cut_m = progress_m - RELEASE_TAIL_M
        if cut_m - self.released_m < RELEASE_STEP_M:
            return None
        i = bisect_right(self.distances, cut_m) - 1
        fraction = (cut_m - self.distances[i]) / self.lengths[i]
        head = self.route[i] + fraction * (self.route[i + 1] - self.route[i])
        return cut_m, [head.tolist(), *self.route[i + 1:].tolist()]


class Reservations:
    """Serialize changes to a run-scoped ledger, with no lock held during motion."""

    def __init__(self, path, robot, session):
        self.path = Path(path)
        self.mutex = self.path.with_suffix(".lock")
        self.robot = robot
        self.session = session

    def _apply(self, operation):
        import fcntl

        with self.mutex.open("a") as lock:
            deadline = time.monotonic() + .12
            while True:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    break
                except BlockingIOError as exc:
                    if time.monotonic() >= deadline:
                        raise ReservationBusy("fleet reservation ledger busy; try again") from exc
                    time.sleep(.005)
            entries = json.loads(self.path.read_text()) if self.path.exists() else {}
            result, changed = operation(entries)
            if changed:
                temporary = self.path.with_suffix(".new")
                temporary.write_text(json.dumps(entries, allow_nan=False), encoding="utf-8")
                os.replace(temporary, self.path)
            return result

    def _mine(self, entries, task):
        entry = entries.get(self.robot)
        if entry is None or entry["session"] != self.session or entry["task"] != task:
            raise ValueError("fleet reservation ownership mismatch")
        return entry

    def register(self, task, route, takeoff, *, now_ns=None):
        created = time.monotonic_ns() if now_ns is None else now_ns
        def register_entry(entries):
            if self.robot in entries:
                raise ValueError("robot still holds a fleet reservation")
            entries[self.robot] = {"session": self.session, "task": task, "route": route,
                                   "takeoff": takeoff, "created": created, "state": "queued"}
            return None, True
        self._apply(register_entry)

    @staticmethod
    def _route_blockers(entries, owner, route):
        return [
            robot for robot, entry in entries.items()
            if robot != owner and entry["state"] in ("active", "blocked")
            and corridors_conflict(route, entry["route"], reserved_separation(owner, robot))
        ]

    @staticmethod
    def _parked_blockers(entries, parked, owner, route):
        return [
            robot for robot, position in parked.items()
            if robot != owner and entries.get(robot, {}).get("state") != "active"
            and corridors_conflict(route, [position], body_radius(owner) + body_radius(robot) + .25)
        ]

    def admit(self, task, parked, *, now_ns=None):
        now = time.monotonic_ns() if now_ns is None else now_ns
        def try_admit(entries):
            mine = self._mine(entries, task)
            if mine["state"] != "queued":
                raise ValueError("fleet reservation is not queued")
            if now - mine["created"] < ADMISSION_BATCH_NS:
                return (False, []), False
            blockers = self._route_blockers(entries, self.robot, mine["route"])
            blockers += self._parked_blockers(entries, parked, self.robot, mine["route"])
            # Time buckets are FIFO, with priority inside a batch. Earlier
            # admitted corridors keep right of way until confirmed stop.
            def priority(robot, entry):
                return (entry["created"] // ADMISSION_BATCH_NS, not entry["takeoff"],
                        robot != "dog", entry["created"], robot)
            for robot, entry in entries.items():
                if (robot != self.robot and entry["state"] == "queued"
                        and priority(robot, entry) < priority(self.robot, mine)
                        and not self._route_blockers(entries, robot, entry["route"])
                        and not self._parked_blockers(entries, parked, robot, entry["route"])
                        and corridors_conflict(mine["route"], entry["route"], reserved_separation(self.robot, robot))):
                    blockers.append(robot)
            if blockers:
                return (False, sorted(set(blockers))), False
            mine["state"] = "active"
            return (True, []), True
        return self._apply(try_admit)

    def replace(self, task, route):
        def replace_entry(entries):
            mine = self._mine(entries, task)
            if mine["state"] != "active" or self._route_blockers(entries, self.robot, route):
                return False, False
            mine["route"] = route
            return True, True
        return self._apply(replace_entry)

    def finish(self, task, confirmed):
        def finish_entry(entries):
            mine = self._mine(entries, task)
            if mine["state"] == "queued" or confirmed:
                del entries[self.robot]
            else:
                mine["state"] = "blocked"
            return None, True
        self._apply(finish_entry)
