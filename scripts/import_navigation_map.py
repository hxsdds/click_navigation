#!/usr/bin/env python3
"""Build, validate and optionally activate a standalone Gazebo navigation map."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np

from navigation_map_runtime import (
    ACTIVE, DEFAULT_SITES, ROBOTS, ROOT, load_manifest, read_json, sha, validate_sites, world_element,
)
from build_world_navigation_grid import collision_elements
from legacy_gazebo_materials import builtin_material_uris, convert_legacy_materials
from click_nav_core import CELL, ORIGIN, SHAPE, GridMap
from smoke_navigation_map import smoke_candidate

PREVIOUS = ACTIVE.with_name("previous_navigation_map.json")
PIPELINE = ("build_world_navigation_grid.py", "audit_world_visual_collision.py",
            "audit_world_navigation_grid.py", "audit_world_cell_clearance.py",
            "prepare_guarded_world_grid.py")


def atomic_write(path, content):
    fd, filename = tempfile.mkstemp(prefix=".navigation-map-", dir=path.parent)
    temporary = Path(filename)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def write_json(path, value):
    atomic_write(path, (json.dumps(value, indent=2, ensure_ascii=False) + "\n").encode())


def relative(path):
    return str(path.relative_to(ROOT))


def run_step(folder, name, script, *arguments):
    log = folder / (name + ".log")
    print(f"{name} -> {relative(log)}", flush=True)
    with log.open("w", encoding="utf-8") as stream:
        status = subprocess.run([sys.executable, "-B", f"scripts/{script}", *map(str, arguments)],
                                cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT, check=False)
    if status.returncode:
        tail = "\n".join(log.read_text(encoding="utf-8").splitlines()[-6:])
        raise RuntimeError(f"{name} failed; see {log}\n{tail}")


def validate_world(path):
    world = world_element(path)
    if next(world.iter("plugin"), None) is not None:
        raise ValueError("MVP worlds use the project's Gazebo systems and cannot contain inline plugins")
    internal_materials = builtin_material_uris(world)
    if any(uri not in internal_materials for uri in world.iter("uri")):
        raise ValueError("MVP worlds must be self-contained, without external resources")
    if len(world.findall("physics")) > 1:
        raise ValueError("MVP worlds support at most one physics profile")
    for name, transform, _, params, bounds in collision_elements(world):
        if not all(np.isfinite(v).all() for v in (transform, params, bounds)):
            raise ValueError(f"non-finite geometry at {name}")
    return world.attrib["name"]


def export_pcd(grid_path, output, *, origin=ORIGIN, shape=SHAPE):
    occupied = np.fromfile(grid_path, dtype=np.uint8).reshape(shape) == 2
    interior = np.zeros(shape, dtype=bool)
    interior[1:-1, 1:-1, 1:-1] = (
        occupied[:-2, 1:-1, 1:-1] & occupied[2:, 1:-1, 1:-1]
        & occupied[1:-1, :-2, 1:-1] & occupied[1:-1, 2:, 1:-1]
        & occupied[1:-1, 1:-1, :-2] & occupied[1:-1, 1:-1, 2:]
    )
    points = origin + (np.argwhere(occupied & ~interior) + .5) * CELL
    header = ("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii\n")
    with output.open("w", encoding="ascii") as stream:
        stream.write(header)
        np.savetxt(stream, points, fmt="%.3f")
    return len(points)


def geometry_gate(comparison, proof):
    bad = [name for name, row in comparison["results"].items()
           if row["dangerous_white_centres"] or row["iou_pct"] < 95
           or row["extra_blocked_pct_of_reference"] > 5]
    if bad:
        raise ValueError("full-map geometry comparison failed for " + ", ".join(bad))
    if any(row["dangerous_cells_with_witness"] or row["not_proven_after_subdivision"]
           for row in proof["results"].values()):
        raise ValueError("guarded map still has unsafe or unproven cells")


def verify_evidence(folder, manifest):
    audited = folder / "verified_geometry"
    comparison = read_json(audited / "world_comparison.json")
    proof = read_json(folder / "verified_cells.json")
    visual = read_json(folder / "visual.json")
    world_hash = manifest["world"]["sha256"]
    masks_hash = sha(audited / "diff_masks.npz")
    layers = {f"drone_k{k:02d}" for k in range(4, manifest["shape"][2] - 4)}
    if (comparison["map_id"] != manifest["navigation_map_id"]
            or comparison["ground_projection_id"] != manifest["ground_grid"]["sha256"]
            or any(item["world_sha256"] != world_hash for item in (comparison, proof, visual))
            or masks_hash != comparison["diff_masks_sha256"] or masks_hash != proof["input_masks_sha256"]
            or visual["unmatched"]
            or set(comparison["results"]) != layers | {"dog_ground"}
            or set(proof["results"]) != layers | {"dog"}):
        raise ValueError("geometry evidence does not match the candidate world and full map")
    geometry_gate(comparison, proof)


def validate_routes(manifest_path, sites_override=None):
    manifest, _, _, sites, map_id = load_manifest(manifest_path, sites_override=sites_override)
    grid_file = ROOT / manifest["known_grid"]["file"]
    dog, drone = GridMap(grid_file, "dog"), GridMap(grid_file, "drone")
    routes = {}
    for robot in ROBOTS:
        grid = dog if robot == "dog" else drone
        offset = .5 if robot == "dog" else 2.7
        start = [*sites[robot]["spawn"][:2], offset]
        goal = sites[robot]["goal"]
        if robot == "dog":
            goal = [*goal, .5]
        try:
            path = grid.plan(start, goal)
            grid.check_segments(path)
        except ValueError as exc:
            raise ValueError(f"{robot} acceptance route {start} -> {goal}: {exc}") from exc
        routes[robot] = {"path": path}
    return {"pass": True, "map_id": map_id, "robots": routes}


def normalized_scene(source_data, profile):
    """Apply explicit per-scene adaptations without modifying the source file."""
    root = ET.fromstring(source_data)
    world = root.find("world")
    if world is None:
        raise ValueError("missing SDF world")
    requested = profile.get("drop_visual_models", [])
    if (not isinstance(requested, list) or any(not isinstance(name, str) for name in requested)
            or len(requested) != len(set(requested))):
        raise ValueError("drop_visual_models must contain distinct SDF model names")
    models = {model.attrib["name"]: model for model in world.findall("model")
              if "name" in model.attrib}
    for name in requested:
        model = models.get(name)
        if (model is None or next(model.iter("visual"), None) is None
                or any(next(model.iter(tag), None) is not None for tag in ("collision", "plugin", "include"))):
            raise ValueError(f"{name}: only static, visual-only models can be omitted")
        if model.findtext("static", "").strip().lower() not in {"true", "1"}:
            raise ValueError(f"{name}: decoration must be explicitly static")
        world.remove(model)
    legacy_materials = convert_legacy_materials(world)
    changes = {"omitted_visual_only_models": requested, "legacy_materials_converted": legacy_materials}
    return (ET.tostring(root, encoding="utf-8", xml_declaration=True)
            if requested or legacy_materials else source_data), changes


def build_candidate(folder, source_data, sites, *, variable=False, profile=None):
    world = folder / "scene.sdf"
    profile = profile or {}
    if variable:
        (folder / "source.sdf").write_bytes(source_data)
        source_data, changes = normalized_scene(source_data, profile)
        write_json(folder / "scene_adjustments.json", changes)
    world.write_bytes(source_data)
    world_name = validate_world(world)
    raw = folder / "raw"
    stem = folder / "navigation"
    first, final = folder / "initial_geometry", folder / "verified_geometry"
    proof_raw, proof_final = folder / "initial_cells.json", folder / "verified_cells.json"
    relative_world = relative(world)
    run_step(folder, "visual", PIPELINE[1], "--world", relative_world, "--output", folder / "visual.json")
    grid_options = ["--variable-grid"] if variable else []
    if profile.get("ground_collision"):
        grid_options += ["--ground-collision", profile["ground_collision"]]
    run_step(folder, "grid", PIPELINE[0], "--world", relative_world, "--output-stem", raw, *grid_options)
    raw_grid = Path(f"{raw}_known_0p3.bin")
    run_step(folder, "initial_geometry", PIPELINE[2], "--world", relative_world,
             "--grid", f"{raw}_known_0p3.bin", "--output-dir", first)
    run_step(folder, "initial_cells", PIPELINE[3], "--world", relative_world,
             "--grid", raw_grid, "--masks", first / "diff_masks.npz", "--output", proof_raw)
    run_step(folder, "guard", PIPELINE[4], "--source-stem", raw, "--output-stem", stem,
             "--comparison", first / "world_comparison.json", "--masks", first / "diff_masks.npz",
             "--guard-report", proof_raw, "--guard-npz", proof_raw.with_suffix(".npz"))
    known, ground = Path(f"{stem}_known_0p3.bin"), Path(f"{stem}_ground_0p3.bin")
    metadata_path = Path(f"{stem}_metadata.json")
    metadata = read_json(metadata_path)
    grid = GridMap(known, "drone")
    run_step(folder, "verified_geometry", PIPELINE[2], "--world", relative_world,
             "--grid", known, "--output-dir", final)
    run_step(folder, "verified_cells", PIPELINE[3], "--world", relative_world,
             "--grid", known, "--masks", final / "diff_masks.npz", "--output", proof_final)
    geometry_gate(read_json(final / "world_comparison.json"), read_json(proof_final))
    cloud = folder / "occupied.pcd"
    count = export_pcd(known, cloud, origin=grid.origin, shape=grid.shape)
    manifest = {
        "version": folder.name, "world_name": world_name, "world": {"file": relative_world, "sha256": sha(world)},
        "map_source": "gazebo_collision", "frame": "map", "cell_m": CELL, "origin": metadata["origin"],
        "grid_contract": metadata["grid_contract"], "shape": metadata["shape"],
        "ground_collision": metadata["ground_collision"],
        "ground_obstacle_band_m": metadata["ground_band_m"], "static_map_only": True,
        "known_grid": {"file": relative(known), "sha256": sha(known)},
        "ground_grid": {"file": relative(ground), "sha256": sha(ground)},
        "source_metadata_sha256": sha(metadata_path), "safety_guard_sha256": metadata["safety_guard_sha256"],
        "navigation_map_id": grid.map_id, "sites": sites,
        "point_cloud": {"file": relative(cloud), "sha256": sha(cloud), "points": count,
                        "source": "occupied_boundary_voxel_centres"},
    }
    candidate = folder / "candidate.json"
    if variable:
        manifest["sites_file"] = relative(folder / "sites.json")
        manifest["source_world_sha256"] = sha(folder / "source.sdf")
    write_json(candidate, manifest)
    if variable:
        try:
            routes = validate_routes(candidate)
        except ValueError as exc:
            routes = {"pass": False, "failure": str(exc)}
        write_json(folder / "routes.json", routes)
    else:
        write_json(folder / "routes.json", validate_routes(candidate))
    return candidate


def process(args):
    import fcntl

    assets = ROOT / "maps/imported"
    assets.mkdir(exist_ok=True)
    with (assets / ".import.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.rollback:
            manifest, *_ = load_manifest(PREVIOUS)
            atomic_write(ACTIVE, PREVIOUS.read_bytes())
            print(f"Rolled back to {manifest['version']}")
            return
        source_data = args.world.read_bytes()
        sites = read_json(args.sites) if args.sites else DEFAULT_SITES
        validate_sites(sites)
        digest = hashlib.sha256(source_data + json.dumps(sites, sort_keys=True).encode()
                                + "".join(sha(ROOT / "scripts" / name) for name in PIPELINE).encode()).hexdigest()
        version = f"{args.name}_{digest[:12]}"
        folder = assets / version
        candidate = folder / "candidate.json"
        report_file = folder / "import_report.json"
        if folder.exists() and not (candidate.exists() and (folder / "routes.json").exists()):
            archive = Path(tempfile.mkdtemp(prefix=f"{version}_attempt_", dir=assets))
            folder.rename(archive / "candidate")
        folder.mkdir(exist_ok=True)
        report = {"version": version, "prepared": False, "activated": False}
        try:
            if not candidate.exists():
                candidate = build_candidate(folder, source_data, sites)
            routes = validate_routes(candidate)
            manifest = read_json(candidate)
            verify_evidence(folder, manifest)
            report.update(prepared=True, map_id=routes["map_id"], point_cloud=manifest["point_cloud"])
            if args.activate:
                if ACTIVE.read_bytes() != candidate.read_bytes():
                    result = smoke_candidate(candidate, sites, routes["map_id"], folder, args.port)
                    atomic_write(PREVIOUS, ACTIVE.read_bytes())
                    atomic_write(ACTIVE, candidate.read_bytes())
                else:
                    result = read_json(folder / "sitl_acceptance.json")
                report["sitl_acceptance"] = relative(folder / "sitl_acceptance.json")
                report["sitl_run_dir"] = result["run_dir"]
                report["activated"] = True
        except (OSError, RuntimeError, ValueError, ET.ParseError, KeyError, StopIteration, KeyboardInterrupt) as exc:
            report["failure"] = str(exc) or type(exc).__name__
            raise
        finally:
            write_json(report_file, report)
        print(json.dumps(report, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", nargs="?", type=Path)
    parser.add_argument("--name")
    parser.add_argument("--sites", type=Path)
    parser.add_argument("--activate", action="store_true")
    parser.add_argument("--rollback", action="store_true")
    parser.add_argument("--port", type=int, default=8790, help="candidate web gateway port")
    args = parser.parse_args()
    if args.rollback:
        if args.world or args.name or args.sites or args.activate:
            parser.error("--rollback is a standalone operation")
    elif (not args.world or args.world.suffix.lower() not in {".world", ".sdf"}
          or not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]{0,39}", args.name or "")):
        parser.error("specify one .world/.sdf file and --name with up to 40 letters, digits or underscores")
    try:
        process(args)
    except (OSError, RuntimeError, ValueError, ET.ParseError, KeyError, StopIteration) as exc:
        print(f"Import failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
