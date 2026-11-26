import math
import json
import hashlib,tempfile
from pathlib import Path
import sys
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'scripts'),str(ROOT/'src/uav_dog_nav2/scripts')]
from click_nav_core import FlightTrajectory, FlightWatchdog, target_coordinates, GridMap, SHAPE, resolve_navigation_grid


class FlightWatchdogTests(unittest.TestCase):
    def test_slow_takeoff_does_not_consume_wall_time_budget(self):
        watchdog = FlightWatchdog(100., [0., 0., 0.])
        # At 22% RTF, 30 seconds of wall time are only 6.6 simulated seconds.
        watchdog.check_progress(106.6, [0., 0., .08])
        watchdog.check_progress(107.5, [0., 0., .18])
        watchdog.check_progress(137.5, [0., 0., .18])
        with self.assertRaisesRegex(ValueError, 'flight stopped making progress'):
            watchdog.check_progress(138., [0., 0., .18])

    def test_replan_keeps_total_duration_budget(self):
        watchdog = FlightWatchdog(100., [0., 0., 0.])
        # Over 180 wall seconds can pass during a long flight at low RTF.
        watchdog.check_duration(146., 25., .6)
        watchdog.reset_progress(275., [5., 0., 4.])
        watchdog.check_progress(281., [5., 0., 4.])
        with self.assertRaisesRegex(ValueError, 'flight timeout'):
            watchdog.check_duration(281., 25., .6)


class StaticNavigationTests(unittest.TestCase):
    def test_candidate_source_metadata_is_bound_to_world_and_grids(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'maps').mkdir()
            known=root/'maps/test_known_0p3.bin';ground=root/'maps/test_ground_0p3.bin';world=root/'world'
            known.write_bytes(b'known');ground.write_bytes(b'ground');world.write_bytes(b'world')
            sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
            meta={'map_source':'gazebo_collision','world':'world','world_sha256':sha(world),
                  'known_sha256':sha(known),'ground_sha256':sha(ground),
                  'cell_m':.3,'shape':list(SHAPE),'origin':[-52.,-40.,0.]}
            (root/'maps/test_metadata.json').write_text(json.dumps(meta))
            path,loaded=resolve_navigation_grid(root,'maps/test_known_0p3.bin')
            self.assertEqual(path,known);self.assertEqual(loaded['map_source'],'gazebo_collision')
            world.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'world_sha256'):resolve_navigation_grid(root,'maps/test_known_0p3.bin')

    def test_geometry_guard_blocks_unsafe_cell_without_changing_raw_state(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);known=root/'map_known_0p3.bin';ground=root/'map_ground_0p3.bin'
            known.write_bytes(np.ones(SHAPE,np.uint8).tobytes())
            ground.write_bytes(np.ones(SHAPE[:2],np.uint8).tobytes())
            dog=np.zeros(SHAPE[:2],np.uint8);drone=np.zeros(SHAPE,np.uint8)
            dog[100,100]=1;drone[100,100,20]=1
            guard=root/'map_safety_guard.npz';np.savez_compressed(guard,dog=dog,drone=drone)
            sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
            metadata={'known_sha256':sha(known),'ground_sha256':sha(ground),
                      'world_sha256':'0'*64,'safety_guard_sha256':sha(guard)}
            (root/'map_metadata.json').write_text(json.dumps(metadata))
            m=GridMap(known,'dog');view=m.view(.5);i=100*SHAPE[0]+100
            self.assertNotEqual(m.map_id,m.known_grid_id)
            self.assertEqual(view['known_grid_id'],sha(known));self.assertEqual(view['map_id'],m.map_id)
            self.assertEqual(view['states'][i],1);self.assertEqual(view['planning_states'][i],1)
            self.assertEqual(view['blocked'][i],1);self.assertEqual(view['reasons'][i],5)
            with self.assertRaisesRegex(ValueError,'insufficient clearance'):
                m.check([-52+100.5*.3,-40+100.5*.3,.5],'goal')
            m=GridMap(known,'drone');self.assertTrue(m.blocked[100,100,20])
            guard.write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'safety guard changed'):GridMap(known,'dog')

    def test_dog_ground_view_matches_planning_and_rejection(self):
        from plan_goal_3d import inflate
        m=GridMap.__new__(GridMap);m.platform='dog';m.radius=.65;m.map_id='test';m.ground_projection_id='ground'
        m.states=np.ones(SHAPE,np.uint8);m.ground_states=np.ones(SHAPE[:2],np.uint8)
        m.ground_states[100,100]=0;m.ground_states[120,120]=2
        m.blocked=np.ones(SHAPE,bool);m.physical=np.ones(SHAPE,bool)
        for mask,radius in ((m.blocked,.65),(m.physical,.35)):
            mask[:,:,1]=inflate((m.ground_states!=1)[:,:,None],radius,.3,vertical_radius=0)[:,:,0]
        view=m.view(.5);idx=lambda x,y:y*SHAPE[0]+x
        self.assertEqual(view['planning_layer_kind'],'ground_band')
        for x,y,state,label in ((100,100,0,'unknown'),(120,120,2,'occupied')):
            i=idx(x,y);self.assertEqual(view['states'][i],1);self.assertEqual(view['planning_states'][i],state)
            with self.assertRaisesRegex(ValueError,label):m.check([-52+(x+.5)*.3,-40+(y+.5)*.3,.5],'goal')
        self.assertEqual(view['reasons'][idx(101,100)],2)
        self.assertEqual(view['reasons'][idx(121,120)],1)
        self.assertEqual(view['reasons'][idx(150,150)],0)
        other=m.view(1.5)
        self.assertEqual(other['planning_layer_kind'],'unavailable')
        self.assertFalse(other['clearance_available']);self.assertFalse(any(other['blocked']));self.assertFalse(any(other['reasons']))
        drone=GridMap.__new__(GridMap);drone.__dict__.update(m.__dict__);drone.platform='drone';drone.radius=.95
        d=drone.view(.5)
        self.assertEqual(d['states'],view['states']);self.assertEqual(d['planning_states'],d['states'])
        self.assertEqual(d['planning_layer_kind'],'voxel_slice')

    def test_manifest_rejects_changed_world_or_map(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'config').mkdir();meta={'cell_m':.3,'shape':list(SHAPE),'origin':[-52.,-40.,0.]}
            for name in ('known_grid','ground_grid','world'):
                (root/name).write_bytes(b'validated');meta[name]={'file':name,'sha256':hashlib.sha256(b'validated').hexdigest()}
            (root/'config/static_navigation_map.json').write_text(json.dumps(meta))
            self.assertEqual(resolve_navigation_grid(root)[0],root/'known_grid')
            (root/'world').write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'world changed'):resolve_navigation_grid(root)
    def test_slice_metadata_is_json_serializable(self):
        m=GridMap.__new__(GridMap);m.platform='drone';m.radius=.95;m.map_id='test';m.ground_projection_id=None
        m.ground_states=None;m.states=np.ones(SHAPE,np.uint8);m.blocked=np.zeros(SHAPE,bool);m.physical=m.blocked
        view=json.loads(json.dumps(m.view(6.)))
        self.assertEqual(view['slice_index'],20);self.assertAlmostEqual(view['slice_center'],6.15)
    def test_three_dimensional_planner_must_rise_and_descend(self):
        for low_wall in (True,False):
            m=GridMap.__new__(GridMap);m.platform='drone';m.ground_states=None
            m.states=np.ones(SHAPE,np.uint8);m.blocked=np.zeros(SHAPE,bool)
            m.blocked[:,:,:4]=True;m.blocked[:,:,32:]=True
            if low_wall:m.blocked[150,:,:18]=True
            else:m.blocked[150,:,12:]=True
            m.physical=m.blocked.copy()
            z=3. if low_wall else 6.
            path=m.plan([-10.,-4.,z],[0.,-4.,z])
            heights=[p[2] for p in path]
            self.assertGreater(max(heights),5.4) if low_wall else self.assertLess(min(heights),3.6)
            self.assertEqual(path[-1],[0.,-4.,z]);m.check_segments(path)
    def test_xyz_goal_contract(self):
        self.assertEqual(target_coordinates({'x':2,'y':3,'z':4},'drone'),[2.,3.,4.])
        self.assertEqual(target_coordinates({'x':2,'y':3},'drone'),[2.,3.,6.])
        self.assertEqual(target_coordinates({'x':2,'y':3,'z':4},'dog'),[2.,3.,.5])
        for z in (0,1.,9.4,math.inf,math.nan):
            with self.assertRaises(ValueError):target_coordinates({'x':0,'y':0,'z':z},'drone')

    def test_trajectory_velocity_acceleration_and_exact_corners(self):
        traj=FlightTrajectory([0.,0.,1.5]);samples=[np.array(traj.point)]
        for goal in ([3.,0.,4.],[3.,-3.,2.]):
            for _ in range(1000):
                p=traj.tick(goal,traj.point,.05);samples.append(np.array(p))
                if traj.done:break
            self.assertTrue(traj.done);np.testing.assert_allclose(traj.point,goal,atol=1e-9)
        velocity=np.diff(samples,axis=0)/.05
        self.assertLessEqual(np.linalg.norm(velocity,axis=1).max(),.6000001)
        self.assertLessEqual(np.abs(velocity[:,2]).max(),.4000001)
        self.assertLessEqual(np.linalg.norm(np.diff(velocity,axis=0)/.05,axis=1).max(),.350001)

    def test_trajectory_lead_pause_sim_pause_and_corner_guard(self):
        t=FlightTrajectory([0.,0.,2.])
        for _ in range(200):t.tick([10.,0.,2.],[0.,0.,2.],.05)
        self.assertLessEqual(math.dist(t.point,[0,0,2]),.6)
        previous=t.point.copy();t.tick([10.,0.,2.],[0,0,2],-1)
        self.assertEqual(t.point,previous)
        with self.assertRaisesRegex(ValueError,'corner'):t.tick([10,1,2],t.point,.05)


if __name__=='__main__':unittest.main()
