import math
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from build_world_navigation_grid import intersects_box, intersects_upright_cylinder, collision_elements, generate, ORIGIN, CELL
from audit_world_cell_clearance import inspect
from audit_world_navigation_grid import reference_collisions
from activate_world_navigation_map import validate_evidence


class WorldGridTests(unittest.TestCase):
    def test_rotated_thin_box_intersects_voxel_without_centre_inside(self):
        angle = math.pi / 4
        transform = np.eye(4)
        transform[:2, :2] = [[math.cos(angle), -math.sin(angle)],
                              [math.sin(angle), math.cos(angle)]]
        points = np.array([[.21, 0., 0.], [.8, -.8, 0.], [0., 0., 0.]])
        actual = intersects_box(points, np.array([.15, .15, .15]), transform, [1., .08, 1.])
        np.testing.assert_array_equal(actual, [True, False, True])

    def test_thin_cylinder_hits_cell_edge_and_rejects_tilt(self):
        transform = np.eye(4)
        points = np.array([[.2, 0., 0.], [.5, .5, 0.], [0., 0., .8]])
        np.testing.assert_array_equal(
            intersects_upright_cylinder(points, np.array([.15]*3), transform, .1, 1.),
            [True, False, False])
        transform[:3, :3] = [[1,0,0],[0,0,-1],[0,1,0]]
        with self.assertRaisesRegex(ValueError, 'tilted'):
            intersects_upright_cylinder(points, np.array([.15]*3), transform, .1, 1.)

    def test_unsupported_semantics_fail_closed(self):
        for xml in (
            '<world><include><uri>model://x</uri></include></world>',
            '<world><model name="moving"><static>false</static></model></world>',
            '<world><model name="x"><static>true</static><link><collision><geometry><mesh><uri>x</uri></mesh></geometry></collision></link></model></world>',
            '<world><model name="x"><static>true</static><pose relative_to="f">0 0 0 0 0 0</pose></model></world>',
        ):
            with self.subTest(xml=xml), self.assertRaises(ValueError):
                collision_elements(ET.fromstring(xml))

    def test_floor_is_support_but_low_step_remains_unknown(self):
        xml='''<sdf><world name="w"><model name="ground"><static>true</static><link name="link">
        <collision name="ground_collision"><pose>0 0 -0.1 0 0 0</pose><geometry><box><size>100 80 .2</size></box></geometry></collision>
        </link></model><model name="step"><static>true</static><link name="l"><collision name="c">
        <pose>0 0 .05 0 0 0</pose><geometry><box><size>1 1 .1</size></box></geometry>
        </collision></link></model></world></sdf>'''
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'world.sdf';path.write_text(xml)
            voxels,ground,_,_=generate(path)
            at=lambda x,y:tuple(np.floor((np.array([x,y])-ORIGIN[:2])/CELL).astype(int))
            self.assertEqual(ground[at(0,0)],0)
            self.assertEqual(ground[at(2,2)],1)
            self.assertEqual(voxels[at(0,0)+(0,)],2)
            self.assertEqual(voxels[at(2,2)+(0,)],1)

    def test_subcell_audit_finds_unsafe_point_inside_white_cell(self):
        # Cell (100,100) has a safe centre, but its near edge approaches a
        # box more closely than the 0.35 m physical radius.
        centre=ORIGIN[:2]+(np.array([100,100])+.5)*CELL
        transform=np.eye(4);transform[:3,3]=[centre[0]+.75,centre[1],.5]
        geometry=ET.fromstring('<geometry><box><size>.6 .6 .7</size></box></geometry>')
        shape=('box',transform,geometry,np.array([.3,.3,.35]))
        result,guard=inspect(np.array([[100,100]]),None,[shape],3)
        self.assertEqual(result['dangerous_cells_with_witness'],1)
        self.assertTrue(guard[0])

    def test_activation_requires_both_platforms_and_matching_cell_proof(self):
        meta={'map_source':'gazebo_collision','known_sha256':'a'*64,'ground_sha256':'b'*64,
              'safety_guard_sha256':'c'*64,'world_sha256':'d'*64,'static_collision_count':1}
        contract='uav-dog-geometry-v1:'+':'.join(meta[k] for k in ('known_sha256','ground_sha256','safety_guard_sha256','world_sha256'))
        map_id=hashlib.sha256(contract.encode()).hexdigest()
        with tempfile.TemporaryDirectory() as folder:
            masks=Path(folder)/'masks';masks.write_bytes(b'data');mask_sha=hashlib.sha256(b'data').hexdigest()
            layers=['dog_ground']+[f'drone_k{k:02d}' for k in range(4,32)]
            comparison={'map_id':map_id,'world_sha256':meta['world_sha256'],'diff_masks_sha256':mask_sha,
                        'results':{k:{'dangerous_white_centres':0,'iou_pct':96,'extra_blocked_pct_of_reference':4} for k in layers}}
            proof={'world_sha256':meta['world_sha256'],'input_masks_sha256':mask_sha,
                   'results':{k:{'dangerous_cells_with_witness':0,'not_proven_after_subdivision':0} for k in ['dog']+layers[1:]}}
            planning={'map_id':map_id,'ground_projection_id':meta['ground_sha256'],'pass':True,'rejected_goals':[]}
            visual={'world_sha256':meta['world_sha256'],'unmatched':[],'collision_count':1,'visual_count':1}
            with self.assertRaisesRegex(ValueError,'three independent dog'):
                validate_evidence(meta,comparison,proof,planning,[],{'map_id':map_id},masks,visual_qa=visual)
            proof['results']['dog']['not_proven_after_subdivision']=1
            with self.assertRaisesRegex(ValueError,'unproven white'):
                validate_evidence(meta,comparison,proof,planning,[],{'map_id':map_id},masks,visual_qa=visual)

    def test_independent_reference_composes_nested_rotations(self):
        world=ET.fromstring('''<world><model name="m"><pose>1 2 0 0 0 1.5707963267948966</pose>
          <link name="l"><pose>1 0 0 0 0 0</pose><collision name="c"><pose>0 2 0 0 0 0</pose>
          <geometry><box><size>1 1 1</size></box></geometry></collision></link></model></world>''')
        name,transform,_=next(reference_collisions(world))
        self.assertEqual(name,'/m/l/c')
        np.testing.assert_allclose(transform[:3,3],[-1,3,0],atol=1e-12)


if __name__ == '__main__':
    unittest.main()
