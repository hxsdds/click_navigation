#!/usr/bin/env python3
"""Bind conservative cell-clearance guards to an existing geometry grid."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--source-stem',required=True);p.add_argument('--output-stem',required=True)
    p.add_argument('--comparison',required=True);p.add_argument('--masks',required=True)
    p.add_argument('--guard-report',required=True);p.add_argument('--guard-npz',required=True)
    a=p.parse_args();src=Path(a.source_stem);dst=Path(a.output_stem)
    def file(stem,suffix):return Path(str(stem)+suffix)
    original=json.loads(file(src,'_metadata.json').read_text());comparison=json.loads(Path(a.comparison).read_text())
    report=json.loads(Path(a.guard_report).read_text())
    if original['map_source']!='gazebo_collision':raise ValueError('expected geometry source')
    if sha(file(src,'_known_0p3.bin'))!=original['known_sha256'] or sha(file(src,'_ground_0p3.bin'))!=original['ground_sha256']:
        raise ValueError('source grid hash changed')
    if comparison['map_id']!=original['known_sha256'] or comparison['ground_projection_id']!=original['ground_sha256']:
        raise ValueError('comparison belongs to a different grid')
    if (report['world_sha256']!=original['world_sha256'] or report['input_masks_sha256']!=sha(a.masks)
            or report['safety_guard_sha256']!=sha(a.guard_npz)):
        raise ValueError('guard proof is not bound to source evidence')
    if sha(original['world'])!=original['world_sha256']:raise ValueError('world changed')
    suffixes=['_known_0p3.bin','_ground_0p3.bin','_safety_guard.npz','_metadata.json']
    if any(file(dst,s).exists() for s in suffixes):raise FileExistsError('refusing to overwrite candidate')
    shutil.copyfile(file(src,suffixes[0]),file(dst,suffixes[0]))
    shutil.copyfile(file(src,suffixes[1]),file(dst,suffixes[1]))
    shutil.copyfile(a.guard_npz,file(dst,suffixes[2]))
    original['safety_guard_sha256']=sha(file(dst,suffixes[2]))
    original['safety_guard_provenance']={'comparison_sha256':sha(a.comparison),
        'comparison_masks_sha256':sha(a.masks),'proof_report_sha256':sha(a.guard_report),
        'method':'reject cells containing physical-clearance counterexamples or lacking a subdivision proof'}
    file(dst,suffixes[3]).write_text(json.dumps(original,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(original,indent=2))


if __name__=='__main__':main()
