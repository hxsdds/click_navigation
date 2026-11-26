#!/usr/bin/env python3
"""Promote a geometry map only with matching, complete navigation evidence.

The generator does not produce an OctoMap: this publishes the actual known,
ground and safety-guard files with their geometry provenance instead.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
from datetime import datetime,timezone


ROOT=Path(__file__).resolve().parents[1]


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def read(path):return json.loads(Path(path).read_text(encoding='utf-8'))
def fail(message):raise ValueError(message)


def validate_evidence(metadata,comparison,cell,planning,dog_audits,drone_audit,masks_path,cold_starts=None,visual_qa=None):
    if metadata.get('map_source')!='gazebo_collision' or not metadata.get('safety_guard_sha256'):
        fail('geometry map and its validated safety guard are required')
    contract='uav-dog-geometry-v1:'+':'.join((metadata['known_sha256'],metadata['ground_sha256'],
                                               metadata['safety_guard_sha256'],metadata['world_sha256']))
    map_id=hashlib.sha256(contract.encode()).hexdigest()
    if comparison['map_id']!=map_id or planning['map_id']!=map_id or not planning['pass']:
        fail('comparison or planning evidence belongs to another map or failed')
    if (comparison.get('world_sha256')!=metadata['world_sha256'] or
            comparison.get('diff_masks_sha256')!=sha(masks_path)):
        fail('comparison is not bound to current world and masks')
    if (comparison.get('unsupported_collision_shapes') or not visual_qa or
            visual_qa.get('world_sha256')!=metadata['world_sha256'] or visual_qa.get('unmatched') or
            visual_qa.get('collision_count')!=metadata['static_collision_count'] or
            visual_qa.get('visual_count')!=metadata['static_collision_count']):
        fail('visual and collision geometry comparison is missing or incomplete')
    if planning['ground_projection_id']!=metadata['ground_sha256']:
        fail('planning evidence belongs to another ground grid')
    if any('timed out' in x['reason'] for x in planning['rejected_goals']):fail('planning timeouts remain')
    if cell['world_sha256']!=metadata['world_sha256'] or cell['input_masks_sha256']!=sha(masks_path):
        fail('cell proof is not bound to current geometry and comparison masks')
    if set(comparison['results'])!={'dog_ground',*(f'drone_k{k:02d}' for k in range(4,32))}:
        fail('comparison does not cover ground and all allowed flight layers')
    if set(cell['results'])!={'dog',*(f'drone_k{k:02d}' for k in range(4,32))}:
        fail('cell proof does not cover ground and all allowed flight layers')
    if any(x['dangerous_cells_with_witness'] or x['not_proven_after_subdivision'] for x in cell['results'].values()):
        fail('unsafe or unproven white cells remain')
    for name,result in comparison['results'].items():
        if result['dangerous_white_centres'] or result['iou_pct']<95 or result['extra_blocked_pct_of_reference']>5:
            fail('full-map comparison failed: '+name)
    if len(dog_audits)<3:fail('three independent dog route audits are required')
    starts=(cold_starts or {}).get('runs',[])
    if (len(starts)<3 or len({s.get('instance_id') for s in starts})!=len(starts) or
            not all(isinstance(s.get('instance_id'),str) and s['instance_id'] for s in starts) or
            not all(s.get('map_id')==map_id and s.get('passed') is True for s in starts)):
        fail('three distinct successful dog cold-start runs are required')
    seen_tasks=set()
    for audit in dog_audits:
        if (audit['map_id']!=map_id or audit.get('unsupported_collision_shapes') or
                len([r for r in audit['results'] if r['state']=='succeeded'])<3 or
                not any(r['state']=='cancelled' for r in audit['results']) or
                not all(r['pass'] and r['state'] in ('succeeded','cancelled') and r['peak_tilt_rad']<=.25 for r in audit['results'])):
            fail('dog motion evidence is incomplete or failed')
        ids={r['task_id'] for r in audit['results']}
        if ids & seen_tasks:fail('dog motion audits reuse tasks')
        seen_tasks.update(ids)
    if (drone_audit['map_id']!=map_id or drone_audit.get('unsupported_collision_shapes') or
            len([r for r in drone_audit['results'] if r['state']=='succeeded'])<5 or
            not any(r['state']=='cancelled' for r in drone_audit['results']) or
            not all(r['pass'] and r['state'] in ('succeeded','cancelled') for r in drone_audit['results'])):
        fail('drone motion evidence is incomplete or failed')
    goals=[r['goal'] for r in drone_audit['results'] if r['state']=='succeeded']
    for target in ((-41.05,22.55,6.15),(-34.15,18.65,6.15)):
        if not any(len(g)==3 and all(abs(x-y)<1e-6 for x,y in zip(g,target)) for g in goals):
            fail('specified drone target lacks motion evidence')
    return map_id


def main():
    p=argparse.ArgumentParser();p.add_argument('--source-stem',required=True);p.add_argument('--stem',required=True)
    p.add_argument('--comparison',required=True);p.add_argument('--masks',required=True);p.add_argument('--cell-proof',required=True)
    p.add_argument('--planning',required=True);p.add_argument('--dog-audit',action='append',default=[]);p.add_argument('--drone-audit',required=True)
    p.add_argument('--dog-cold-start-report',required=True)
    p.add_argument('--visual-qa',required=True)
    p.add_argument('--backup-manifest',required=True);a=p.parse_args()
    for stem in (a.source_stem,a.stem):
        if Path(stem).name!=stem or not stem.replace('_','').isalnum():fail('use a plain map basename')
    source=ROOT/'maps'/a.source_stem;dest=ROOT/'maps'/a.stem
    def named(base,suffix):return Path(str(base)+suffix)
    suffixes=('_known_0p3.bin','_ground_0p3.bin','_safety_guard.npz','_metadata.json')
    metadata=read(named(source,suffixes[3]));world=ROOT/metadata['world']
    for suffix,key in zip(suffixes[:3],('known_sha256','ground_sha256','safety_guard_sha256')):
        if sha(named(source,suffix))!=metadata[key]:fail('source hash mismatch: '+suffix)
    if sha(world)!=metadata['world_sha256']:fail('world changed')
    map_id=validate_evidence(metadata,read(ROOT/a.comparison),read(ROOT/a.cell_proof),read(ROOT/a.planning),
                             [read(ROOT/x) for x in a.dog_audit],read(ROOT/a.drone_audit),ROOT/a.masks,
                             read(ROOT/a.dog_cold_start_report),read(ROOT/a.visual_qa))
    for suffix in suffixes:
        if named(dest,suffix).exists() and sha(named(dest,suffix))!=sha(named(source,suffix)):
            fail('refusing to overwrite a different frozen map: '+suffix)
    manifest=ROOT/'config/static_navigation_map.json';backup=ROOT/a.backup_manifest
    if backup.exists():fail('backup already exists; choose a new path')
    backup.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(manifest,backup)
    for suffix in suffixes:
        if not named(dest,suffix).exists():shutil.copyfile(named(source,suffix),named(dest,suffix))
    out={'version':a.stem,'created_utc':datetime.now(timezone.utc).isoformat(),
         'map_source':'gazebo_collision','frame':'map','origin':metadata['origin'],'cell_m':metadata['cell_m'],
         'shape':metadata['shape'],'ground_obstacle_band_m':metadata['ground_band_m'],
         'ground_support_policy':metadata['ground_support_policy'],'static_map_only':True,
         'localization_source':'Gazebo ground-truth TF; not independent localization SLAM',
         'known_grid':{'file':str(named(dest,suffixes[0]).relative_to(ROOT)),'sha256':metadata['known_sha256']},
         'ground_grid':{'file':str(named(dest,suffixes[1]).relative_to(ROOT)),'sha256':metadata['ground_sha256']},
         'world':{'file':metadata['world'],'sha256':metadata['world_sha256']},
         'safety_guard_sha256':metadata['safety_guard_sha256'],'navigation_map_id':map_id,
         'source_metadata_sha256':sha(named(dest,suffixes[3])),
         'comparison_evidence':a.comparison,'cell_proof':a.cell_proof,'planning_evidence':a.planning,'visual_qa':a.visual_qa,
         'dog_audits':a.dog_audit,'dog_cold_start_report':a.dog_cold_start_report,'drone_audit':a.drone_audit}
    fd,tmp=tempfile.mkstemp(prefix='.navigation-map-',suffix='.json',dir=manifest.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf-8') as f:json.dump(out,f,indent=2);f.write('\n')
        os.replace(tmp,manifest)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)
    print(json.dumps(out,indent=2))


if __name__=='__main__':main()
