#!/usr/bin/env python3
"""Compare static collision and visual geometry in each SDF link."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from audit_world_clearance import surfaces


def signature(geometry):
    if geometry is None or len(geometry)!=1:raise ValueError('missing or ambiguous geometry')
    element=geometry[0]
    if element.tag=='box':return ('box',tuple(float(x) for x in element.findtext('size').split()))
    if element.tag=='cylinder':return ('cylinder',float(element.findtext('radius')),float(element.findtext('length')))
    raise ValueError('unsupported visual or collision geometry: '+element.tag)


def main():
    p=argparse.ArgumentParser();p.add_argument('--world',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    path=Path(a.world);world=ET.parse(path).getroot().find('world')
    groups=defaultdict(lambda:{'collision':[],'visual':[]})
    for kind,name,transform,geometry in surfaces(world):
        groups[name.rsplit('/',1)[0]][kind].append((name,transform,signature(geometry)))
    unmatched=[]
    for link,items in groups.items():
        visuals=items['visual'];used=set()
        for name,transform,geometry in items['collision']:
            match=next((i for i,(vn,vt,vg) in enumerate(visuals)
                        if i not in used and geometry==vg and np.allclose(transform,vt,atol=1e-8)),None)
            if match is None:unmatched.append({'link':link,'collision':name})
            else:used.add(match)
        unmatched.extend({'link':link,'visual':v[0]} for i,v in enumerate(visuals) if i not in used)
    result={'world_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
            'collision_count':sum(len(v['collision']) for v in groups.values()),
            'visual_count':sum(len(v['visual']) for v in groups.values()),'unmatched':unmatched}
    Path(a.output).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    return 1 if unmatched else 0


if __name__=='__main__':raise SystemExit(main())
