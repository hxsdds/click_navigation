#!/usr/bin/env python3
"""Build a conservative static grid from supported canonical SDF collisions.

This is an explicitly labelled Gazebo-geometry source, not sensor mapping.
Unsupported SDF semantics fail closed: no output grid is produced.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from audit_world_clearance import surfaces

CELL = .3
ORIGIN = np.array([-52., -40., 0.])
SHAPE = (346, 266, 36)
GROUND_BAND = (.15, .90)
EPS = 1e-9


def intersects_box(centres, half, transform, size):
    """Separating-axis test: axis-aligned voxel against oriented collision box."""
    rotation = transform[:3, :3]
    delta = centres - transform[:3, 3]
    ext = np.asarray(size, dtype=float) / 2
    axes = list(np.eye(3)) + [rotation[:, i] for i in range(3)]
    axes += [np.cross(a, rotation[:, i]) for a in np.eye(3) for i in range(3)]
    hit = np.ones(len(centres), dtype=bool)
    for axis in axes:
        if np.dot(axis, axis) < 1e-18:
            continue
        ra = np.dot(np.abs(axis), half)
        rb = np.dot(np.abs(rotation.T @ axis), ext)
        # Face contact without positive overlap does not fill the adjacent cell.
        hit &= np.abs(delta @ axis) < ra + rb - EPS
    return hit


def intersects_upright_cylinder(centres, half, transform, radius, length):
    rotation = transform[:3, :3]
    if not np.allclose(np.abs(rotation[:, 2]), [0, 0, 1], atol=1e-8):
        raise ValueError('tilted cylinders are not supported')
    delta = np.abs(centres - transform[:3, 3])
    xy = np.maximum(delta[:, :2] - half[:2], 0.)
    return ((np.sum(xy * xy, axis=1) < radius * radius - EPS) &
            (delta[:, 2] < half[2] + length / 2 - EPS))


def collision_elements(world):
    if world.findall('.//include') or world.findall('.//frame'):
        raise ValueError('includes and named frames require explicit resolution')
    for pose in world.findall('.//pose'):
        if pose.attrib:
            raise ValueError('pose attributes require explicit frame/rotation handling')
    for model in world.findall('model'):
        if model.findtext('static', 'false').strip().lower() not in ('true', '1'):
            raise ValueError('non-static world model: ' + str(model.get('name')))
    result = []
    for kind, name, transform, geometry in surfaces(world):
        if kind != 'collision':
            continue
        if geometry is None or len(geometry) != 1:
            raise ValueError('invalid collision geometry: ' + name)
        shape = geometry[0]
        if shape.tag == 'box':
            size = np.array([float(v) for v in shape.findtext('size', '').split()])
            if size.shape != (3,) or np.any(size <= 0):
                raise ValueError('invalid box: ' + name)
            bound = np.abs(transform[:3, :3]) @ (size / 2)
            params = size
        elif shape.tag == 'cylinder':
            radius = float(shape.findtext('radius')); length = float(shape.findtext('length'))
            if radius <= 0 or length <= 0:
                raise ValueError('invalid cylinder: ' + name)
            if not np.allclose(np.abs(transform[:3, 2]), [0, 0, 1], atol=1e-8):
                raise ValueError('tilted cylinder: ' + name)
            bound = np.array([radius, radius, length / 2]); params = (radius, length)
        else:
            raise ValueError('unsupported collision shape: ' + name + ' ' + shape.tag)
        result.append((name, transform, shape.tag, params, bound))
    if not result:
        raise ValueError('no collisions')
    return result


def paint(grid, origin, cell_sizes, collision):
    _, transform, kind, params, bound = collision
    centre = transform[:3, 3]
    lo = np.maximum(0, np.floor((centre - bound - origin) / cell_sizes).astype(int))
    hi = np.minimum(grid.shape, np.ceil((centre + bound - origin) / cell_sizes).astype(int))
    if np.any(hi <= lo):
        return
    index = np.indices(tuple(hi - lo)).reshape(3, -1).T + lo
    centres = origin + (index + .5) * cell_sizes
    half = cell_sizes / 2
    if kind == 'box':
        hits = intersects_box(centres, half, transform, params)
    else:
        hits = intersects_upright_cylinder(centres, half, transform, *params)
    index = index[hits]
    grid[tuple(index.T)] = 2


def generate(world_path):
    root = ET.parse(world_path).getroot()
    world = root.find('world')
    if world is None:
        raise ValueError('world not found')
    shapes = collision_elements(world)
    floor = [s for s in shapes if s[0] == '/ground/link/ground_collision']
    if len(floor) != 1 or floor[0][2] != 'box':
        raise ValueError('expected one rectangular ground support')
    _, transform, _, size, _ = floor[0]
    if not np.allclose(transform[:3, :3], np.eye(3)) or abs(transform[2, 3] + size[2]/2) > EPS:
        raise ValueError('ground support must be horizontal with top at z=0')
    xlo, ylo = transform[:2, 3] - size[:2]/2
    xhi, yhi = transform[:2, 3] + size[:2]/2
    x0 = ORIGIN[0] + np.arange(SHAPE[0])*CELL
    y0 = ORIGIN[1] + np.arange(SHAPE[1])*CELL
    # A full XY cell must lie over the supported ground footprint.
    support = ((x0[:, None] >= xlo-EPS) & (x0[:, None]+CELL <= xhi+EPS) &
               (y0[None, :] >= ylo-EPS) & (y0[None, :]+CELL <= yhi+EPS))
    grid = np.broadcast_to(support[:, :, None], SHAPE).astype(np.uint8).copy()
    ground = support[:, :, None].astype(np.uint8)
    # A raised surface below the ordinary obstacle band may be a step.  Its
    # traversability is not established by the flat-ground body model, so
    # conservatively keep its footprint unknown instead of inventing flat ground.
    low_surface = np.zeros(ground.shape, dtype=np.uint8)
    for shape in shapes:
        if shape[0] == floor[0][0]:
            continue
        paint(grid, ORIGIN, np.array([CELL]*3), shape)
        paint(ground, np.array([ORIGIN[0], ORIGIN[1], GROUND_BAND[0]]),
              np.array([CELL, CELL, GROUND_BAND[1]-GROUND_BAND[0]]), shape)
        paint(low_surface, np.array([ORIGIN[0], ORIGIN[1], 0.]),
              np.array([CELL, CELL, GROUND_BAND[0]]), shape)
    ground[(ground == 1) & (low_surface == 2)] = 0
    return grid, ground[:, :, 0], shapes, [xlo, xhi, ylo, yhi]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--world', required=True)
    parser.add_argument('--output-stem', required=True)
    args = parser.parse_args()
    world = Path(args.world); stem = Path(args.output_stem)
    paths = [Path(str(stem)+'_known_0p3.bin'), Path(str(stem)+'_ground_0p3.bin'),
             Path(str(stem)+'_metadata.json')]
    if any(p.exists() for p in paths):
        raise FileExistsError('refusing to overwrite existing candidate files')
    grid, ground, shapes, roi = generate(world)
    paths[0].write_bytes(grid.tobytes()); paths[1].write_bytes(ground.tobytes())
    info = {'map_source':'gazebo_collision', 'world':str(world),
            'world_sha256':hashlib.sha256(world.read_bytes()).hexdigest(),
            'generator':'scripts/build_world_navigation_grid.py',
            'generator_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'origin':ORIGIN.tolist(),'cell_m':CELL,'shape':list(SHAPE),
            'ground_band_m':list(GROUND_BAND),'ground_support_roi_xy':roi,
            'ground_support_policy':'non-floor collision above z=0 and below 0.15 m is unknown terrain unless occupied in the ground band',
            'static_collision_count':len(shapes),
            'shapes':{'box':sum(s[2]=='box' for s in shapes),
                      'cylinder':sum(s[2]=='cylinder' for s in shapes)},
            'dynamic_models_included':False,
            'known_sha256':hashlib.sha256(grid.tobytes()).hexdigest(),
            'ground_sha256':hashlib.sha256(ground.tobytes()).hexdigest()}
    paths[2].write_text(json.dumps(info,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(info,indent=2))


if __name__ == '__main__':
    main()
