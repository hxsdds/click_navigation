#!/usr/bin/env python3
"""Bound clearance throughout each previously uncertain white grid cell.

Uses signed-distance 1-Lipschitz bounds and adaptive subdivision. A centre
sample that violates physical clearance is a concrete counterexample; a cell
is proved safe only when every child region has a sufficient lower bound.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from audit_click_navigation import distances
from audit_world_navigation_grid import ground_bounds, shapes_from_world

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/uav_dog_nav2/scripts'))
from click_nav_core import CELL, ORIGIN, SHAPE, GridMap


def distance_samples(points, shapes, dog, origin, shape, floor):
    best=np.full(len(points),np.inf)
    zs=np.linspace(.15,.90,16) if dog else (None,)
    for name,t,g,extent in shapes:
        if dog and name==floor:
            continue
        xy=(np.abs(points[:,0]-t[0,3])<=extent[0]+1.1)&(np.abs(points[:,1]-t[1,3])<=extent[1]+1.1)
        if not dog:
            xy &= np.abs(points[:,2]-t[2,3])<=extent[2]+1.1
        idx=np.flatnonzero(xy)
        if not len(idx):continue
        if dog:
            for z in zs:
                if abs(z-t[2,3])>extent[2]+1.1:continue
                xyz=np.column_stack((points[idx,:2],np.full(len(idx),z)))
                best[idx]=np.minimum(best[idx],distances(xyz,t,g))
        else:
            best[idx]=np.minimum(best[idx],distances(points[idx],t,g))
    xmin, xmax, ymin, ymax = ground_bounds(shapes, floor, origin, shape)
    edge=np.minimum.reduce([points[:,0]-xmin,xmax-points[:,0],points[:,1]-ymin,ymax-points[:,1]])
    if not dog:
        grid_edge=np.minimum.reduce([points[:,0]-origin[0],origin[0]+shape[0]*CELL-points[:,0],
                                     points[:,1]-origin[1],origin[1]+shape[1]*CELL-points[:,1],
                                     points[:,2],shape[2]*CELL-points[:,2]])
        edge=np.minimum(edge,grid_edge)
    return np.minimum(best,edge)


def inspect(indices, k, shapes, depth, origin=ORIGIN, shape=SHAPE, floor='/ground/link/ground_collision'):
    dog=k is None
    dimension=2 if dog else 3
    centres=origin[:2]+(indices+.5)*CELL
    if not dog:centres=np.column_stack((centres,np.full(len(indices),(k+.5)*CELL)))
    parent=np.arange(len(indices),dtype=int);half=CELL/2
    risky=np.zeros(len(indices),bool);unresolved=np.zeros(len(indices),bool);witnesses=[]
    radius=.35 if dog else .65
    offsets=np.array(np.meshgrid(*([[-1.,1.]]*dimension),indexing='ij')).reshape(dimension,-1).T
    for level in range(depth+1):
        if not len(centres):break
        dist=distance_samples(centres,shapes,dog,origin,shape,floor)
        danger=dist<radius-1e-8
        for index in np.flatnonzero(danger)[:max(0,10-len(witnesses))]:
            witnesses.append({'grid_index':indices[parent[index]].tolist(),
                              'point':centres[index].tolist(),'clearance_m':float(dist[index])})
        risky[parent[danger]]=True
        # Ground vertical sampling bounds the unsampled height by 2.5 cm.
        proven=dist-half*np.sqrt(dimension)-(0.025 if dog else 0.)>=radius-1e-8
        pending=~danger&~proven
        if level==depth:
            unresolved[parent[pending]]=True
            break
        centres=centres[pending];parent=parent[pending];half/=2
        centres=(centres[:,None,:]+offsets[None,:,:]*half).reshape(-1,dimension)
        parent=np.repeat(parent,len(offsets))
    unresolved &= ~risky
    return {'cells':len(indices),'dangerous_cells_with_witness':int(risky.sum()),
            'not_proven_after_subdivision':int(unresolved.sum()),
            'proved_safe':int(len(indices)-risky.sum()-unresolved.sum()),'witnesses':witnesses}, risky|unresolved


def main():
    p=argparse.ArgumentParser();p.add_argument('--world',required=True);p.add_argument('--masks',required=True)
    p.add_argument('--grid');p.add_argument('--output',required=True);p.add_argument('--depth',type=int,default=3);args=p.parse_args()
    shapes=shapes_from_world(args.world);m=np.load(args.masks);out={}
    grid = GridMap(args.grid, 'drone') if args.grid else None
    origin, shape, floor = (grid.origin, grid.shape, grid.ground_collision) if grid else (
        ORIGIN, SHAPE, '/ground/link/ground_collision')
    dog_guard=np.zeros(shape[:2],dtype=np.uint8);drone_guard=np.zeros(shape,dtype=np.uint8)
    for label,k in [('dog',None)]+[(f'drone_k{k:02}',k) for k in range(4, shape[2]-4)]:
        indices=np.argwhere(m[label+'_unproven'])
        out[label],guard=inspect(indices,k,shapes,args.depth,origin,shape,floor)
        selected=indices[guard]
        if k is None:dog_guard[tuple(selected.T)]=1
        else:drone_guard[selected[:,0],selected[:,1],k]=1
        print(label,out[label],flush=True)
    guard_path=Path(args.output).with_suffix('.npz')
    np.savez_compressed(guard_path,dog=dog_guard,drone=drone_guard)
    Path(args.output).write_text(json.dumps({'method':'adaptive signed-distance Lipschitz bounds',
        'world_sha256':hashlib.sha256(Path(args.world).read_bytes()).hexdigest(),
        'input_masks_sha256':hashlib.sha256(Path(args.masks).read_bytes()).hexdigest(),
        'safety_guard_sha256':hashlib.sha256(guard_path.read_bytes()).hexdigest(),
        'depth':args.depth,'ground_vertical_sampling_m':.05,'results':out},indent=2)+'\n')


if __name__=='__main__':main()
