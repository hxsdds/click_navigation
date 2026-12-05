"""Translate the Classic palette used by imported Gazebo worlds."""

from copy import deepcopy
import xml.etree.ElementTree as ET

_LEGACY_URI = "file://media/materials/scripts/gazebo.material"
# Plain colours from gz-sim8's bundled media/gazebo.material. Classic Glass
# has no Harmonic palette entry; use a neutral tint and preserve visual alpha.
_COLORS = {
    "Gazebo/DarkGrey": (".175 .175 .175 1", ".175 .175 .175 1", ".175 .175 .175 1"),
    "Gazebo/Grey": (".3 .3 .3 1", ".7 .7 .7 1", ".01 .01 .01 1"),
    "Gazebo/White": ("1 1 1 1", "1 1 1 1", ".1 .1 .1 1"),
    "Gazebo/Red": ("1 0 0 1", "1 0 0 1", ".1 .1 .1 1"),
    "Gazebo/Blue": ("0 0 1 1", "0 0 1 1", ".1 .1 .1 1"),
    "Gazebo/Glass": (".45 .55 .6 1", ".65 .75 .8 1", ".3 .3 .3 1"),
}


def _legacy_script(material):
    if material is not None:
        script = material.find("script")
        if script is not None and [uri.text for uri in script.findall("uri")] == [_LEGACY_URI]:
            return script
    return None


def convert_legacy_materials(world):
    changes = 0
    for visual in world.iter("visual"):
        material = visual.find("material")
        script = _legacy_script(material)
        if script is None:
            continue
        name = script.findtext("name", "").strip()
        colors = _COLORS.get(name)
        if colors is None:
            continue
        for tag, color in zip(("ambient", "diffuse", "specular"), colors):
            if material.find(tag) is None:
                ET.SubElement(material, tag).text = color
        material.remove(script)
        changes += 1
    return changes


def builtin_material_uris(world):
    """The fixed Classic palette URI is an internal Gazebo resource."""
    allowed = set()
    for visual in world.iter("visual"):
        script = _legacy_script(visual.find("material"))
        if script is not None:
            allowed.add(script.find("uri"))
    return allowed


def _visuals(element, path=()):
    for model in element.findall("model"):
        model_path = (*path, model.get("name"))
        for link in model.findall("link"):
            for visual in link.findall("visual"):
                yield (*model_path, link.get("name"), visual.get("name")), visual
        yield from _visuals(model, model_path)


def restore_removed_materials(world, source_world):
    """Restore palette declarations removed by the old importer."""
    before = dict(_visuals(source_world))
    for key, visual in _visuals(world):
        material = visual.find("material")
        if material is None or len(material):
            continue
        original = before.get(key)
        if original is None:
            continue
        script = _legacy_script(original.find("material"))
        if script is not None:
            material.append(deepcopy(script))
