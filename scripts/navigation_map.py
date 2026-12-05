#!/usr/bin/env python3
"""Build navigation maps, select a default and edit map-local spawn sites."""

import argparse
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import re
import sys
from xml.etree import ElementTree as ET

from import_navigation_map import (
    PIPELINE, PREVIOUS, atomic_write, build_candidate, validate_routes, verify_evidence, write_json,
)
from navigation_map_runtime import ACTIVE, DEFAULT_SITES, ROBOTS, ROOT, load_manifest, read_json, sha, validate_sites
from resolve_local_world_models import inline_world_models
from smoke_navigation_map import smoke_candidate

ASSETS = ROOT / "maps/imported"
V8_PROFILE = ROOT / "config/chemical_plant_v8_import.json"


def output(value):
    print(json.dumps(value, ensure_ascii=False, indent=2))


def available_candidates():
    return sorted(ASSETS.glob("*/candidate.json"))


def select(reference):
    if reference is None:
        return ACTIVE
    versions = [(path, read_json(path)["version"]) for path in available_candidates()]
    chosen = [path for path, name in versions if name == reference]
    if len(chosen) == 1:
        return chosen[0]
    for path, name in versions:
        if name.rsplit("_", 1)[0] == reference:
            chosen.append(path)
    if len(chosen) != 1:
        choices = ", ".join(path.parent.name for path in chosen)
        raise ValueError(f"ambiguous map {reference}; choose {choices}" if chosen else f"unknown map {reference}")
    return chosen[0]


def profile_for(source_data, requested):
    profile = read_json(requested) if requested else {}
    source_hash = hashlib.sha256(source_data).hexdigest()
    if not requested and V8_PROFILE.exists():
        v8 = read_json(V8_PROFILE)
        if v8["source_sha256"] == source_hash:
            profile = v8
    if not isinstance(profile, dict):
        raise ValueError("the import profile must be a JSON object")
    if "source_sha256" in profile and profile["source_sha256"] != source_hash:
        raise ValueError("scene profile SHA256 does not match the input file")
    return profile


def describe(path):
    manifest, _, world_name, sites, map_id = load_manifest(path, check_sites=False)
    shape, origin, cell = manifest["shape"], manifest["origin"], manifest["cell_m"]
    default = read_json(ACTIVE)
    active = manifest["version"] == default["version"]
    runtime = default if active else manifest
    cloud = manifest.get("point_cloud")
    audit_path = (ROOT / cloud["file"]).with_name("sitl_acceptance.json") if cloud else None
    audit = read_json(audit_path) if audit_path and audit_path.exists() else None
    return {
        "version": manifest["version"], "map_id": map_id, "world": world_name,
        "bounds_m": [origin, [round(v + n * cell, 6) for v, n in zip(origin, shape)]],
        "shape": shape, "cell_m": cell, "sites": sites,
        "wind_policy": "calm" if runtime.get("runtime_calm_wind") is True else "scene",
        "point_cloud": cloud,
        "sitl": {"report": str(audit_path.relative_to(ROOT)), "pass": audit.get("pass", False),
                 "profile_matches": audit.get("sites") == sites if "sites" in audit else None} if audit else None,
        "active": active,
    }


def build(args):
    if args.world.suffix.lower() not in {".world", ".sdf"}:
        raise ValueError("navigation build currently accepts .world and .sdf files")
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]{0,39}", args.name):
        raise ValueError("map name must contain up to 40 letters, digits or underscores and start with a letter")
    original = args.world.read_bytes()
    profile = profile_for(original, args.profile)
    data, dependencies = inline_world_models(original, args.model_root) if args.model_root else (original, {})
    sites = read_json(args.sites) if args.sites else profile.get("sites", DEFAULT_SITES)
    validate_sites(sites, (1.2, math.inf))
    recipe = [sha(ROOT / "scripts" / name)
              for name in PIPELINE + ("import_navigation_map.py", "legacy_gazebo_materials.py")]
    payload = data + json.dumps([profile, sites, recipe], sort_keys=True).encode()
    if dependencies:
        payload += original + json.dumps({key: value["sha256"] for key, value in dependencies.items()},
                                        sort_keys=True).encode()
    digest = hashlib.sha256(payload).hexdigest()[:12]
    folder = ASSETS / f"{args.name}_{digest}"
    candidate = folder / "candidate.json"
    if folder.exists() and not (candidate.exists() and (folder / "routes.json").exists()):
        from tempfile import mkdtemp

        folder.rename(Path(mkdtemp(prefix=".failed_", dir=ASSETS)) / folder.name)
    folder.mkdir(exist_ok=True)
    result = {"version": folder.name, "prepared": False}
    try:
        if not candidate.exists():
            build_candidate(folder, data, sites, variable=True, profile=profile)
            if dependencies:
                (folder / "original_world.sdf").write_bytes(original)
                write_json(folder / "resolved_local_models.json", dependencies)
        manifest = read_json(candidate)
        verify_evidence(folder, manifest)
        route_file = folder / "sites.json"
        edited = read_json(route_file) if route_file.exists() else {}
        routes = edited.get("validation") or read_json(folder / "routes.json")
        result = {**describe(candidate), "prepared": True, "routes": routes}
    except (OSError, ValueError, RuntimeError, ET.ParseError, KeyError) as exc:
        result["failure"] = str(exc)
        raise
    finally:
        write_json(folder / "build_report.json", result)
    output(result)


def use(args):
    candidate = select(args.map)
    manifest, _, _, sites, map_id = load_manifest(candidate)
    verify_evidence(candidate.parent, manifest)
    routes = validate_routes(candidate)
    if args.dry_run:
        output({"map": manifest["version"], "dry_run": True, "routes": routes,
                "wind_policy": "calm" if args.calm_wind else "scene"})
        return
    # Geometry and sites are pinned for the complete flight before changing
    # the default pointer. CLI edits use the same lock as this operation.
    pending = candidate
    if args.calm_wind:
        manifest["runtime_calm_wind"] = True
        pending = candidate.with_name("calm_runtime_manifest.json")
        write_json(pending, manifest)
    smoke_candidate(pending, sites, map_id, candidate.parent, args.port)
    if pending.read_bytes() != ACTIVE.read_bytes():
        atomic_write(PREVIOUS, ACTIVE.read_bytes())
        atomic_write(ACTIVE, pending.read_bytes())
    output(describe(ACTIVE))


def spawn_set(args):
    path = select(args.map)
    manifest, _, _, current, _ = load_manifest(path, check_sites=False)
    if not manifest.get("sites_file"):
        raise ValueError("build this map with the new command before editing its spawn profile")
    sites = deepcopy(current)
    spawn = sites[args.robot]["spawn"]
    goal = sites[args.robot]["goal"]
    goal[0] += args.x - spawn[0]
    goal[1] += args.y - spawn[1]
    spawn[:2] = [args.x, args.y]
    if args.yaw is not None:
        if args.robot != "dog":
            raise ValueError("--yaw applies to Go2 only")
        spawn[2] = args.yaw
    routes = validate_routes(path, sites)
    if not args.dry_run:
        write_json(ROOT / manifest["sites_file"], {"sites": sites, "validation": routes})
    output({"version": manifest["version"], "robot": args.robot, "site": sites[args.robot],
            "dry_run": args.dry_run, "validated_routes": list(routes["robots"])})


def list_maps(_args):
    active = read_json(ACTIVE)["version"]
    maps = []
    for candidate in available_candidates():
        m = read_json(candidate)
        audit = candidate.parent / "sitl_acceptance.json"
        maps.append({"version": m["version"], "active": m["version"] == active,
                     "point_cloud": m.get("point_cloud", {}).get("file"),
                     "sitl_pass": read_json(audit).get("pass") if audit.exists() else None})
    output({"default": active, "maps": maps})


def rollback(_args):
    load_manifest(PREVIOUS)
    atomic_write(ACTIVE, PREVIOUS.read_bytes())
    output(describe(ACTIVE))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True)
    cmd = commands.add_parser("build")
    cmd.add_argument("world", type=Path)
    cmd.add_argument("--name", required=True)
    cmd.add_argument("--profile", type=Path)
    cmd.add_argument("--sites", type=Path)
    cmd.add_argument("--model-root", type=Path, action="append", default=[],
                     help="resolve world-level model:// references from a local directory")
    cmd.set_defaults(action=build)
    cmd = commands.add_parser("use")
    cmd.add_argument("map")
    cmd.add_argument("--port", type=int, default=8790)
    cmd.add_argument("--dry-run", action="store_true")
    cmd.add_argument("--calm-wind", action="store_true",
                     help="use a calm runtime world while preserving source scene geometry")
    cmd.set_defaults(action=use)
    cmd = commands.add_parser("inspect")
    cmd.add_argument("map", nargs="?")
    cmd.set_defaults(action=lambda args: output(describe(select(args.map))))
    commands.add_parser("list").set_defaults(action=list_maps)
    commands.add_parser("rollback").set_defaults(action=rollback)
    spawn = commands.add_parser("spawn").add_subparsers(required=True)
    cmd = spawn.add_parser("show")
    cmd.add_argument("--map")
    cmd.set_defaults(action=lambda args: output(describe(select(args.map))["sites"]))
    cmd = spawn.add_parser("set")
    cmd.add_argument("--map")
    cmd.add_argument("--robot", choices=ROBOTS, required=True)
    cmd.add_argument("--x", type=float, required=True)
    cmd.add_argument("--y", type=float, required=True)
    cmd.add_argument("--yaw", type=float)
    cmd.add_argument("--dry-run", action="store_true")
    cmd.set_defaults(action=spawn_set)
    args = parser.parse_args()
    try:
        if args.action in (build, use, spawn_set, rollback):
            import fcntl

            ASSETS.mkdir(exist_ok=True)
            with (ASSETS / ".import.lock").open("a") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                args.action(args)
        else:
            args.action(args)
    except KeyboardInterrupt:
        print("Map operation cancelled", file=sys.stderr)
        return 130
    except (ValueError, OSError, RuntimeError, ET.ParseError, KeyError) as exc:
        print(f"Map operation failed: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
