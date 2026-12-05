"""Inline explicitly supplied local Gazebo models into standalone SDF."""

import hashlib
from pathlib import Path
import re
import xml.etree.ElementTree as ET


def model_path(name, roots):
    matches = []
    for root in roots:
        directory = (root / name).resolve()
        if not directory.is_relative_to(root):
            raise ValueError(f"model {name} escapes its configured model directory")
        if not directory.is_dir():
            continue
        sdf = directory / "model.sdf"
        config = directory / "model.config"
        if not sdf.is_file() and config.is_file():
            files = [entry.text.strip() for entry in ET.parse(config).getroot().findall("sdf") if entry.text]
            if len(set(files)) != 1:
                raise ValueError(f"{name}: model.config must select one SDF file")
            sdf = directory / files[0]
        resolved = sdf.resolve()
        if not resolved.is_relative_to(directory):
            raise ValueError(f"{name}: model source must be inside its model directory")
        if not resolved.is_file():
            raise ValueError(f"{name}: missing model.sdf")
        matches.append(resolved)
    if len(matches) != 1:
        raise ValueError(f"{name}: expected exactly one local model in the supplied roots")
    return matches[0]


def inline_world_models(data, model_roots):
    roots = tuple(dict.fromkeys(Path(root).resolve() for root in model_roots))
    for root in roots:
        if not root.is_dir():
            raise ValueError(f"model root does not exist: {root}")
    tree = ET.fromstring(data)
    worlds = tree.findall("world")
    if len(worlds) != 1:
        raise ValueError("expected one SDF world")
    world = worlds[0]
    direct = world.findall("include")
    if len(direct) != len(list(world.iter("include"))):
        raise ValueError("the local model importer accepts world-level includes")
    dependencies = {}
    for include in direct:
        if include.attrib or any(child.tag not in {"uri", "name", "pose", "static"} for child in include):
            raise ValueError("unsupported include options")
        uri = include.findtext("uri", "").strip()
        identifier = re.fullmatch(r"model://([A-Za-z0-9_][A-Za-z0-9_.-]*)", uri)
        if identifier is None:
            raise ValueError(f"unsupported local model URI: {uri}")
        asset = model_path(identifier[1], roots)
        payload = asset.read_bytes()
        parsed = ET.fromstring(payload)
        models = parsed.findall("model")
        if parsed.tag != "sdf" or len(models) != 1:
            raise ValueError(f"{asset}: model SDF must contain one model")
        model = models[0]
        if next(model.iter("include"), None) is not None:
            raise ValueError(f"{asset}: nested model includes are outside this import contract")
        name = include.findtext("name", "").strip()
        if name:
            model.set("name", name)
        for tag in ("pose", "static"):
            override = include.find(tag)
            if override is not None:
                for previous in model.findall(tag):
                    model.remove(previous)
                model.insert(0, override)
        index = list(world).index(include)
        world.remove(include)
        world.insert(index, model)
        dependencies[uri] = {"source": str(asset), "sha256": hashlib.sha256(payload).hexdigest()}
    names = [model.get("name") for model in world.findall("model")]
    if len(names) != len(set(names)):
        raise ValueError("model names must be unique after resolving includes")
    return (ET.tostring(tree, encoding="utf-8", xml_declaration=True) if direct else data), dependencies
