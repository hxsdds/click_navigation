"""Local dynamic occupancy and geometry for simulation click navigation."""

import itertools
import math

import numpy as np

from click_nav_core import CELL, ORIGIN


SENSOR_TIMEOUT_S = 1.5
OCCUPANCY_TTL_S = .65
REPLAN_AFTER_S = 2.6
MAX_WAIT_S = 35.
REPLAN_BUDGET_S = 5.
RESUME_CLEAR_S = .35
MAX_RANGE_M = 7.
TRUTH_RADIUS_M = .36
CELL_RADIUS_M = CELL * math.sqrt(3) / 2
NEARBY_CELLS = tuple(itertools.product((-1, 0, 1), repeat=3))


def scan_points(msg):
    ranges = np.asarray(msg.ranges, dtype=float)
    use = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges < min(msg.range_max, MAX_RANGE_M))
    angles = msg.angle_min + np.flatnonzero(use) * msg.angle_increment
    distance = ranges[use]
    return np.column_stack((distance * np.cos(angles), distance * np.sin(angles), np.zeros(len(distance))))


def sensor_points_in_map(points, position, quaternion, offset):
    """Transform XYZ samples from a model-aligned sensor into map coordinates."""
    q = np.asarray(quaternion, dtype=float)
    q /= np.linalg.norm(q)
    samples = np.asarray(points, dtype=float)
    vectors = samples[np.isfinite(samples).all(axis=1)] + offset
    cross = 2 * np.cross(q[:3], vectors)
    return position + vectors + q[3] * cross + np.cross(q[:3], cross)


def latest_pose_at(samples, stamp, tolerance_ns=170_000_000):
    if not samples:
        return None
    closest = min(samples, key=lambda sample: abs(sample[0] - stamp))
    return closest[1:] if abs(closest[0] - stamp) <= tolerance_ns else None


def corridor(points, distance):
    result = [points[0]]
    for start, end in zip(points, points[1:]):
        length = math.dist(start, end)
        if length > distance:
            result.append([a + (b - a) * distance / length for a, b in zip(start, end)])
            break
        result.append(end)
        distance -= length
    return result


def route_conflicts(points, obstacles, clearance):
    if not obstacles:
        return False
    centers = np.asarray([point for point, _ in obstacles])
    margins = np.asarray([radius + clearance for _, radius in obstacles])
    for a, b in zip(points, points[1:] or points):
        start, delta = np.asarray(a), np.asarray(b) - a
        length_sq = delta @ delta
        offsets = centers - start
        ratio = np.clip(offsets @ delta / length_sq, 0., 1.) if length_sq > 0. else np.zeros(len(centers))
        if np.any(np.linalg.norm(offsets - ratio[:, None] * delta, axis=1) <= margins):
            return True
    return False


class ObstacleLayer:
    def __init__(self, grid, source, *, static_geometry=None):
        self.grid = grid
        self.source = source
        self.last_stamp = 0
        self.last_frame = None
        self.frames = 0
        self.cells = {}
        self.truth = None
        self.static_geometry = static_geometry

    def accept_stamp(self, stamp, now):
        if stamp <= self.last_stamp:
            return False
        self.last_stamp = stamp
        self.last_frame = now
        self.frames += 1
        return True

    def fresh(self, now):
        return self.last_frame is not None and now - self.last_frame < SENSOR_TIMEOUT_S

    def update_truth(self, point, stamp, now):
        if self.accept_stamp(stamp, now):
            self.truth = (point, TRUTH_RADIUS_M)

    def update_sensor(self, points, position, peers, stamp, now):
        if stamp <= self.last_stamp:
            return
        self.commit_sensor(self.sensor_cells(points, position, peers), stamp, now)

    def sensor_cells(self, points, position, peers, *, sensor_origin=None):
        dog = self.grid.platform == "dog"
        points = np.asarray(points).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        base = [*position[:2], .45] if dog else position
        distance = np.linalg.norm(points[:, :2] - base[:2], axis=1) if dog else np.linalg.norm(points - base, axis=1)
        use = (distance > (.42 if dog else .70)) & (distance <= MAX_RANGE_M)
        if not dog:
            use &= points[:, 2] > .16
        points = points[use]
        for peer in peers:
            center = [*peer[:2], .45] if dog else peer
            if dog and peer[2] > 1.1:
                continue
            coordinates = points[:, :2] if dog else points
            points = points[np.linalg.norm(coordinates - center[:coordinates.shape[1]], axis=1) > .78]
        projected = points.copy() if dog else points
        if dog:
            projected[:, 2] = .45
        indices = np.floor((projected - getattr(self.grid, "origin", ORIGIN)) / CELL).astype(int)
        shape = np.array(self.grid.states.shape)
        in_grid = ((indices >= 0) & (indices < shape)).all(axis=1)
        indices = indices[in_grid]
        states = self.grid.ground_states if dog else self.grid.states
        if dog and states is None:
            states = self.grid.states[:, :, 1]
        index = indices[:, :states.ndim]
        eligible = states[tuple(index.T)] == 1
        indices, index = indices[eligible], index[eligible]
        near_wall = np.zeros(len(indices), dtype=bool)
        offsets = NEARBY_CELLS if not dog else (item[:2] for item in NEARBY_CELLS if item[2] == 0)
        upper = np.array(states.shape) - 1
        for offset in offsets:
            neighbours = np.clip(index + offset, 0, upper)
            near_wall |= states[tuple(neighbours.T)] == 2
        if self.static_geometry is None or sensor_origin is None:
            use = ~near_wall
        else:
            use = np.ones(len(indices), dtype=bool)
            use[near_wall] = ~self.static_geometry.matches(sensor_origin, points[in_grid][eligible][near_wall])
        return tuple(map(tuple, np.unique(indices[use], axis=0)))

    def commit_sensor(self, cells, stamp, now):
        if not self.accept_stamp(stamp, now):
            return
        self.expire(now)
        self.cells.update(dict.fromkeys(cells, now))

    def expire(self, now):
        self.cells = {key: observed for key, observed in self.cells.items() if now - observed < OCCUPANCY_TTL_S}

    def obstacles(self, now):
        if not self.fresh(now):
            return []
        if self.source == "truth":
            point, radius = self.truth
            if self.grid.platform == "dog":
                if not .09 <= point[2] <= 1.25:
                    return []
                point = [*point[:2], .45]
            return [(point, radius)]
        return [((getattr(self.grid, "origin", ORIGIN) + (np.asarray(cell) + .5) * CELL).tolist(), CELL_RADIUS_M) for cell in self.cells]

    def snapshot(self, now):
        obstacles = self.obstacles(now)
        return {"source": self.source, "fresh": self.fresh(now), "frames": self.frames,
                "age_s": None if self.last_frame is None else now - self.last_frame,
                "count": len(obstacles),
                "static_filter": ("ray_match" if self.static_geometry is not None else "voxel_neighbourhood")
                if self.source == "sensor" else None,
                "obstacles": [{"center": center, "radius_m": radius} for center, radius in obstacles[:48]]}
