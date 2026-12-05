"""First-return geometry for the hash-validated Gazebo world."""

import xml.etree.ElementTree as ET

import numpy as np

from build_world_navigation_grid import collision_elements


def slab_intervals(origin, directions, half):
    moving = np.abs(directions) > 1e-12
    a = np.divide(-half - origin, directions, out=np.zeros_like(directions), where=moving)
    b = np.divide(half - origin, directions, out=np.zeros_like(directions), where=moving)
    inside = np.abs(origin) <= half
    near = np.where(moving, np.minimum(a, b), np.where(inside, -np.inf, np.inf))
    far = np.where(moving, np.maximum(a, b), np.where(inside, np.inf, -np.inf))
    return near.max(axis=1), far.min(axis=1)


def cylinder_intervals(origin, directions, radius, length):
    near, far = slab_intervals(origin[2:], directions[:, 2:], np.array([length / 2]))
    xy = directions[:, :2]
    a = np.sum(xy * xy, axis=1)
    b = xy @ origin[:2]
    c = origin[:2] @ origin[:2] - radius * radius
    discriminant = b * b - a * c
    root = np.sqrt(np.maximum(0., discriminant))
    moving = a > 1e-12
    entry = np.divide(-b - root, a, out=np.full_like(a, -np.inf if c <= 0 else np.inf), where=moving)
    exit = np.divide(-b + root, a, out=np.full_like(a, np.inf if c <= 0 else -np.inf), where=moving)
    return np.maximum(near, np.where(discriminant >= 0., entry, np.inf)), np.minimum(far, exit)


class StaticSensorGeometry:
    def __init__(self, world_path, tolerance_m):
        self.tolerance_m = tolerance_m
        world = ET.parse(world_path).getroot().find("world")
        self.shapes = collision_elements(world)

    def matches(self, sensor_origin, endpoints):
        """Match measured endpoints to the first surface along their rays."""
        if not len(endpoints):
            return np.zeros(0, dtype=bool)
        sensor_origin = np.asarray(sensor_origin)
        delta = endpoints - sensor_origin
        ranges = np.linalg.norm(delta, axis=1)
        valid = ranges > 1e-9
        directions = np.divide(delta, ranges[:, None], out=np.zeros_like(delta), where=valid[:, None])
        first = np.full(len(ranges), np.inf)
        limits = ranges + self.tolerance_m
        for _, transform, kind, params, bound in self.shapes:
            center = transform[:3, 3]
            near, far = slab_intervals(sensor_origin - center, directions, bound)
            candidates = np.flatnonzero(valid & (far >= np.maximum(near, 0.))
                                        & (near <= np.minimum(limits, first)))
            if not len(candidates):
                continue
            rotation = transform[:3, :3]
            local_origin = (sensor_origin - center) @ rotation
            local_directions = directions[candidates] @ rotation
            if kind == "box":
                near, far = slab_intervals(local_origin, local_directions, params / 2)
            else:
                near, far = cylinder_intervals(local_origin, local_directions, *params)
            hit = np.where((far >= near) & (far >= 0.), np.where(near >= 0., near, far), np.inf)
            first[candidates] = np.minimum(first[candidates], hit)
        return valid & (np.abs(first - ranges) <= self.tolerance_m)
