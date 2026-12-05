#!/usr/bin/env python3
"""Validate and pin a single map manifest for a simulation run."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/uav_dog_nav2/scripts"))
from click_nav_core import GridMap, resolve_navigation_grid

ACTIVE = ROOT / "config/static_navigation_map.json"
ROBOTS = ("dog", "uav1", "uav2", "uav3")
DEFAULT_SITES = {
    "dog": {"spawn": [-4., -6., 0.], "goal": [-3.1, -6.]},
    "uav1": {"spawn": [-4., -4.], "goal": [-4., -3.55, 2.7]},
    "uav2": {"spawn": [-7., -4.], "goal": [-7., -3.55, 2.7]},
    "uav3": {"spawn": [-1., -4.], "goal": [-1., -3.55, 2.7]},
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def world_element(path):
    root = ET.parse(path).getroot()
    worlds = root.findall("world")
    if root.tag != "sdf" or len(worlds) != 1:
        raise ValueError("expected one standalone SDF world")
    world = worlds[0]
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", world.get("name", "")):
        raise ValueError("world name must start with a letter and contain only letters, digits or underscores")
    return world


def validate_sites(sites, height_limits=(1.2, 9.3)):
    if not isinstance(sites, dict) or set(sites) != set(ROBOTS):
        raise ValueError("sites must define dog, uav1, uav2 and uav3")
    for robot, value in sites.items():
        for key, length in (("spawn", 3 if robot == "dog" else 2),
                            ("goal", 2 if robot == "dog" else 3)):
            coordinates = value.get(key) if isinstance(value, dict) else None
            if (not isinstance(coordinates, list) or len(coordinates) != length
                    or not all(type(c) in (int, float) and math.isfinite(c) for c in coordinates)):
                raise ValueError(f"{robot}.{key} requires {length} finite numbers")
        if robot != "dog" and not height_limits[0] <= value["goal"][2] <= height_limits[1]:
            raise ValueError(f"{robot}.goal altitude must be in {height_limits} m")
    for i, robot in enumerate(ROBOTS):
        for peer in ROBOTS[i+1:]:
            if math.dist(sites[robot]["spawn"][:2], sites[peer]["spawn"][:2]) < 1.5:
                raise ValueError(f"{robot} and {peer} spawn positions are too close")


def manifest_sites(manifest):
    path = manifest.get("sites_file")
    profile = ROOT / path if path else None
    if profile and profile.exists():
        saved = read_json(profile)
        return saved.get("sites", saved)
    return manifest.get("sites", DEFAULT_SITES)


def load_manifest(path, override=None, *, sites_override=None, check_sites=True):
    path = ROOT / path
    grid_file, manifest = resolve_navigation_grid(ROOT, manifest_path=path)
    canonical = ROOT / manifest["world"]["file"]
    world_name = world_element(canonical).attrib["name"]
    if manifest.get("world_name", world_name) != world_name:
        raise ValueError("manifest world name does not match SDF")
    sites = sites_override if sites_override is not None else manifest_sites(manifest)
    if "point_cloud" in manifest:
        cloud = manifest["point_cloud"]
        if sha(ROOT / cloud["file"]) != cloud["sha256"]:
            raise ValueError("point cloud changed since map generation")
    if override:
        grid_file, metadata = resolve_navigation_grid(ROOT, override)
        if metadata is None or metadata.get("world_sha256") != manifest["world"]["sha256"]:
            raise ValueError("grid override must belong to the selected Gazebo world")
    grid = GridMap(grid_file, "drone")
    if not override and grid.map_id != manifest.get("navigation_map_id", grid.map_id):
        raise ValueError("navigation map ID does not match the manifest")
    if check_sites:
        validate_spawns(grid_file, grid, sites)
    return manifest, canonical, world_name, sites, grid.map_id


def validate_spawns(grid_file, grid, sites):
    validate_sites(sites, grid.height_limits)
    dog = GridMap(grid_file, "dog")
    dog.check([*sites["dog"]["spawn"][:2], .5], "dog spawn")
    for robot in ROBOTS[1:]:
        xy = sites[robot]["spawn"]
        try:
            grid.check_takeoff(xy)
            grid.check([*xy, 2.7], "takeoff top")
        except ValueError as exc:
            raise ValueError(f"{robot} spawn {xy}: {exc}") from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=ACTIVE)
    parser.add_argument("--pin", type=Path, required=True)
    parser.add_argument("--known-grid")
    args = parser.parse_args()
    # Read the mutable pointer once, then validate that exact snapshot.
    args.pin.write_bytes((ROOT / args.manifest).read_bytes())
    manifest, canonical, world, sites, map_id = load_manifest(args.pin, args.known_grid)
    manifest.pop("sites_file", None)
    manifest["sites"] = sites
    args.pin.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(canonical)
    print(world)
    print(map_id)
    for robot in ROBOTS:
        for value in sites[robot]["spawn"]:
            print(value)
    print(manifest["version"])
    print("calm" if manifest.get("runtime_calm_wind") is True else "scene")
    archived_source = canonical.with_name("source.sdf")
    source_hash = manifest.get("source_world_sha256")
    if source_hash and archived_source.exists():
        if sha(archived_source) != source_hash:
            raise ValueError("archived material source changed since import")
        print(archived_source)
    else:
        print("")


if __name__ == "__main__":
    main()
