#!/usr/bin/env python3
"""Independent centre-to-SDF comparison of grid clearance and static geometry.

The checker uses signed-distance equations, not the generator's voxel/shape
intersection routine. Ground-band reference samples height every 5 cm; this
is a diagnostic approximation and does not prove continuous band clearance.
"""
import argparse
import hashlib
import json
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from audit_click_navigation import distances

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/uav_dog_nav2/scripts'))
from click_nav_core import GridMap, CELL, ORIGIN, SHAPE


def reference_collisions(element, parent=None, prefix=''):
    """Independent nested SDF pose traversal for reference calculations."""
    parent=np.eye(4) if parent is None else parent
    for child in element:
        if child.tag in ('include','frame'):
            raise ValueError('unsupported SDF frame/include in reference')
        if child.tag not in ('model','link','collision'):
            continue
        pose=child.find('pose')
        if pose is not None and pose.attrib:
            raise ValueError('unsupported SDF pose attributes in reference')
        values=[float(x) for x in ((pose.text if pose is not None else None) or '0 0 0 0 0 0').split()]
        if len(values)!=6:raise ValueError('unsupported SDF pose format')
        x,y,z,roll,pitch,yaw=values
        cr,sr=np.cos(roll),np.sin(roll);cp,sp=np.cos(pitch),np.sin(pitch);cy,sy=np.cos(yaw),np.sin(yaw)
        rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
        ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
        rz=np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])
        local=np.eye(4);local[:3,:3]=rz@ry@rx;local[:3,3]=[x,y,z]
        transform=parent@local;name=prefix+'/'+child.get('name',child.tag)
        if child.tag=='collision':yield name,transform,child.find('geometry')
        else:yield from reference_collisions(child,transform,name)


def shapes_from_world(path):
    shapes = []
    world=ET.parse(path).getroot().find('world')
    for model in world.findall('model'):
        if model.findtext('static','false').strip().lower() not in ('true','1'):
            raise ValueError('non-static world model in reference: '+str(model.get('name')))
    for name,transform,geometry in reference_collisions(world):
        if geometry is None:
            raise ValueError('missing geometry: '+name)
        box = geometry.find('box/size'); cyl = geometry.find('cylinder')
        if box is not None:
            half = np.array([float(x) for x in box.text.split()])/2
            extent = np.abs(transform[:3,:3]) @ half
        elif cyl is not None:
            radius = float(cyl.findtext('radius')); length = float(cyl.findtext('length'))
            if not np.allclose(np.abs(transform[:3,2]), [0,0,1], atol=1e-8):
                raise ValueError('unsupported tilted cylinder: '+name)
            extent = np.array([radius,radius,length/2])
        else:
            raise ValueError('unsupported geometry: '+name)
        shapes.append((name,transform,geometry,extent))
    return shapes


def clearance_layer(shapes, xs, ys, zs):
    """Reference minimum signed distance to every static collision."""
    result = np.full((len(xs),len(ys)), np.inf)
    for name, transform, geom, extent in shapes:
        # Local windows cover the thresholds used below; omit far obstacles.
        x = np.flatnonzero(np.abs(xs-transform[0,3]) <= extent[0]+2.0)
        y = np.flatnonzero(np.abs(ys-transform[1,3]) <= extent[1]+2.0)
        if not len(x) or not len(y):
            continue
        relevant_z = [z for z in zs if abs(z-transform[2,3]) <= extent[2]+2.0]
        if not relevant_z:
            continue
        xx, yy = np.meshgrid(xs[x],ys[y],indexing='ij')
        nearest = np.full(xx.size,np.inf)
        for z in relevant_z:
            points = np.column_stack((xx.ravel(),yy.ravel(),np.full(xx.size,z)))
            nearest = np.minimum(nearest, distances(points,transform,geom))
        region = np.ix_(x,y)
        result[region] = np.minimum(result[region],nearest.reshape(xx.shape))
    return result


def ground_bounds(shapes, ground_collision='/ground/link/ground_collision', origin=ORIGIN, shape=SHAPE):
    floor = next((entry for entry in shapes if entry[0] == ground_collision), None)
    if floor is None:
        return [origin[0], origin[0] + shape[0] * CELL, origin[1], origin[1] + shape[1] * CELL]
    _, transform, _, extent = floor
    x, y = transform[:2, 3]
    hx, hy = extent[:2]
    return [x - hx, x + hx, y - hy, y + hy]


def report(white, clearance, roi, physical, planning, altitude_valid=True, cell_cover=0.):
    # Known ground footprint gives a fixed ROI, independent of the map state.
    ref = roi & (clearance >= planning-1e-9) if altitude_valid else np.zeros(roi.shape,bool)
    dangerous = roi & white & (clearance < physical-1e-9)
    extra_blocked = ref & ~white
    union = roi & (ref | white)
    inter = roi & ref & white
    return {'roi_cells':int(roi.sum()),'white_cells':int((roi & white).sum()),
            'reference_allowed_cells':int(ref.sum()),
            'dangerous_white_centres':int(dangerous.sum()),
            'white_cells_not_proven_safe_for_full_cell':int((roi & white & (clearance < physical+cell_cover-1e-9)).sum()),
            'extra_blocked_cells':int(extra_blocked.sum()),
            'extra_blocked_pct_of_reference':float(100*extra_blocked.sum()/max(1,ref.sum())),
            'iou_pct':float(100*inter.sum()/max(1,union.sum()))}, dangerous, extra_blocked


def main():
    p=argparse.ArgumentParser();p.add_argument('--world',required=True);p.add_argument('--grid',required=True)
    p.add_argument('--output-dir',required=True);args=p.parse_args()
    out=Path(args.output_dir);out.mkdir(parents=True,exist_ok=True)
    shapes=shapes_from_world(args.world)
    dog=GridMap(args.grid,'dog');drone=GridMap(args.grid,'drone')
    origin, shape = drone.origin, drone.shape
    xs=origin[0]+(np.arange(shape[0])+.5)*CELL
    ys=origin[1]+(np.arange(shape[1])+.5)*CELL
    xmin, xmax, ymin, ymax = ground_bounds(shapes, dog.ground_collision, origin, shape)
    roi=((xs[:,None]>=xmin)&(xs[:,None]<xmax)&(ys[None,:]>=ymin)&(ys[None,:]<ymax))
    ground_shapes=[s for s in shapes if s[0]!=dog.ground_collision]
    ground_clear=clearance_layer(ground_shapes,xs,ys,np.linspace(.15,.9,16))
    edge=np.minimum.reduce(np.broadcast_arrays(xs[:,None]-xmin,xmax-xs[:,None],ys[None,:]-ymin,ymax-ys[None,:]))
    ground_clear=np.minimum(ground_clear,edge)
    dogwhite=(dog.ground_states==1)&~dog.blocked[:,:,1]
    result={};masks={}
    result['dog_ground'],masks['dog_danger'],masks['dog_extra']=report(dogwhite,ground_clear,roi,.35,.65,cell_cover=CELL*np.sqrt(2)/2)
    masks['dog_white']=roi & dogwhite
    masks['dog_reference']=roi & (ground_clear>=.65-1e-9)
    masks['dog_unproven']=roi & dogwhite & (ground_clear<.35+CELL*np.sqrt(2)/2-1e-9)
    for k in drone.flight_layers:
        z=(k+.5)*CELL
        # The geometry exporter certifies only the air volume above the floor
        # footprint. Outside that footprint the grid remains unknown.
        map_edge=np.minimum.reduce(np.broadcast_arrays(
            xs[:,None]-origin[0], origin[0]+shape[0]*CELL-xs[:,None],
            ys[None,:]-origin[1], origin[1]+shape[1]*CELL-ys[None,:],
            np.full(roi.shape,min(z,shape[2]*CELL-z))))
        clear=clearance_layer(shapes,xs,ys,[z]);clear=np.minimum(np.minimum(clear,map_edge),edge)
        white=(drone.states[:,:,k]==1)&~drone.blocked[:,:,k]
        key=f'drone_k{k:02d}'
        result[key],masks[key+'_danger'],masks[key+'_extra']=report(white,clear,roi,.65,.95,cell_cover=CELL*np.sqrt(3)/2)
        masks[key+'_white']=roi & white
        masks[key+'_reference']=roi & (clear>=.95-1e-9)
        masks[key+'_unproven']=roi & white & (clear<.65+CELL*np.sqrt(3)/2-1e-9)
        result[key]['slice_bounds_m']=[k*CELL,(k+1)*CELL]
    np.savez_compressed(out/'diff_masks.npz',**masks)
    payload={'world':args.world,'map_id':dog.map_id,'ground_projection_id':dog.ground_projection_id,
             'world_sha256':hashlib.sha256(Path(args.world).read_bytes()).hexdigest(),
             'diff_masks_sha256':hashlib.sha256((out/'diff_masks.npz').read_bytes()).hexdigest(),
             'reference_method':'independent signed-distance centres; ground band 5 cm height sampling',
             'roi_xy_m':[xmin,xmax,ymin,ymax],'roi_definition':'entire ground collision footprint',
             'collision_count':len(shapes),'unsupported_collision_shapes':[],
             'thresholds':{'dog_physical':.35,'dog_planning':.65,'drone_physical':.65,'drone_planning':.95},
             'results':result}
    (out/'world_comparison.json').write_text(json.dumps(payload,indent=2)+'\n')
    print(json.dumps(payload,indent=2))


if __name__=='__main__':main()
