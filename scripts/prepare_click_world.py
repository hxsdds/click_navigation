#!/usr/bin/env python3
"""Prepare an audited world for Go2 physics and PX4 simulation sensors."""
import argparse,hashlib,json
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET
from legacy_gazebo_materials import convert_legacy_materials, restore_removed_materials

p=argparse.ArgumentParser();p.add_argument('source');p.add_argument('output')
p.add_argument('--calm-wind',action='store_true')
p.add_argument('--material-source',type=Path)
args=p.parse_args()
src=Path(args.source);dst=Path(args.output)
tree=ET.parse(src);world=tree.getroot().find('world');physics=world.find('physics')
if physics is None:
    physics=ET.SubElement(world,'physics',name='click_navigation',type='ode')
for tag, value in (('max_step_size','0.001'),('real_time_update_rate','1000')):
    setting=physics.find(tag)
    if setting is None:
        setting=ET.SubElement(physics,tag)
    setting.text=value
added_sensor_settings = []
if world.find('spherical_coordinates') is None:
    # A synthetic ENU reference lets NavSat and Magnetometer publish data in
    # worlds that provide only local Cartesian coordinates.
    geo = ET.SubElement(world, 'spherical_coordinates')
    for tag, value in (
            ('surface_model', 'EARTH_WGS84'), ('world_frame_orientation', 'ENU'),
            ('latitude_deg', '47.397971057728974'), ('longitude_deg', '8.546163739800146'),
            ('elevation', '0'), ('heading_deg', '0')):
        ET.SubElement(geo, tag).text = value
    added_sensor_settings.append(geo)
if world.find('magnetic_field') is None:
    field = ET.SubElement(world, 'magnetic_field')
    field.text = '6e-06 2.3e-05 -4.2e-05'
    added_sensor_settings.append(field)
if args.calm_wind:
    for setting in world.findall('wind'):
        world.remove(setting)
if args.material_source:
    restore_removed_materials(world, ET.parse(args.material_source).getroot().find('world'))
materials_converted=convert_legacy_materials(world)

def geometry_xml(element, omit_sensor_settings=()):
    snapshot = deepcopy(element)
    allowed = {'physics', *omit_sensor_settings}
    if args.calm_wind:
        allowed.add('wind')
    for node in list(snapshot):
        if node.tag in allowed:
            snapshot.remove(node)
    for visual in snapshot.iter('visual'):
        material = visual.find('material')
        if material is not None:
            visual.remove(material)
    return ET.tostring(snapshot)

# Compare all elements except the permitted runtime settings and material.
original=ET.parse(src).getroot().find('world')
assert geometry_xml(world, [item.tag for item in added_sensor_settings]) == geometry_xml(original)
dst.parent.mkdir(parents=True,exist_ok=True);tree.write(dst,encoding='utf-8',xml_declaration=True)
dst.with_suffix('.manifest.json').write_text(json.dumps({'source':str(src),'source_sha256':hashlib.sha256(src.read_bytes()).hexdigest(),
    'physics_step_seconds':.001,'canonical_geometry_unchanged':True,
    'added_simulation_sensor_settings':[setting.tag for setting in added_sensor_settings],
    'wind_policy':'calm' if args.calm_wind else 'scene',
    'legacy_materials_converted':materials_converted},indent=2))
