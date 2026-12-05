"""ROS-independent map contract and motion primitives for click navigation."""
import hashlib
import json
import itertools
import math
import time
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import plan_3d
from plan_goal_3d import inflate, simplify_grid_path

CELL = .3
ORIGIN = np.array([-52., -40., 0.])
SHAPE = (346, 266, 36)
TERMINAL = {"succeeded", "cancelled", "failed", "rejected"}


def grid_geometry(metadata):
    origin = tuple(metadata['origin'])
    shape = tuple(metadata['shape'])
    if (metadata['cell_m'] != CELL or len(origin) != 3 or origin[2] != 0.
            or not all(type(v) in (int, float) and math.isfinite(v) for v in origin)
            or len(shape) != 3 or not all(type(v) is int and v > 0 for v in shape)
            or shape[2] < 15 or math.prod(shape) > 16_000_000):
        raise ValueError('invalid grid geometry or more than 16 million cells')
    if metadata.get('grid_contract') != 2 and (origin != tuple(ORIGIN) or shape != SHAPE):
        raise ValueError('variable grid geometry requires grid_contract=2')
    return origin, shape


def resolve_navigation_grid(root, override=None, *, manifest_path=None):
    root=Path(root)
    if override:
        path=root/override
        suffix='_known_0p3.bin'
        sidecar=Path(str(path)[:-len(suffix)]+'_metadata.json') if str(path).endswith(suffix) else None
        if sidecar is None or not sidecar.exists():
            return path,None
        metadata=json.loads(sidecar.read_text(encoding='utf-8'))
        ground=Path(str(path)[:-len(suffix)]+'_ground_0p3.bin')
        for filename,key in ((path,'known_sha256'),(ground,'ground_sha256'),(root/metadata['world'],'world_sha256')):
            if hashlib.sha256(filename.read_bytes()).hexdigest()!=metadata[key]:
                raise ValueError(f'candidate {key} changed since generation')
        if metadata.get('safety_guard_sha256'):
            guard=Path(str(path)[:-len(suffix)]+'_safety_guard.npz')
            if hashlib.sha256(guard.read_bytes()).hexdigest()!=metadata['safety_guard_sha256']:
                raise ValueError('candidate safety guard changed since validation')
        grid_geometry(metadata)
        return path,metadata
    metadata=json.loads((root/(manifest_path or 'config/static_navigation_map.json')).read_text(encoding='utf-8'))
    for field in ('known_grid','ground_grid','world'):
        path=root/metadata[field]['file']
        if hashlib.sha256(path.read_bytes()).hexdigest()!=metadata[field]['sha256']:
            raise ValueError(f'{field} changed since map validation; rebuild and validate the map')
    grid_geometry(metadata)
    if metadata.get('map_source')=='gazebo_collision':
        candidate_path,candidate=resolve_navigation_grid(root,metadata['known_grid']['file'])
        if candidate is None or candidate.get('map_source')!='gazebo_collision' or not candidate.get('safety_guard_sha256'):
            raise ValueError('geometry map requires its validated safety guard and metadata')
        sidecar=Path(str(candidate_path)[:-len('_known_0p3.bin')]+'_metadata.json')
        if (grid_geometry(candidate) != grid_geometry(metadata) or
                candidate['world_sha256']!=metadata['world']['sha256'] or
                candidate['ground_sha256']!=metadata['ground_grid']['sha256'] or
                candidate['safety_guard_sha256']!=metadata.get('safety_guard_sha256') or
                hashlib.sha256(sidecar.read_bytes()).hexdigest()!=metadata.get('source_metadata_sha256')):
            raise ValueError('geometry map manifest differs from its validated candidate')
        return candidate_path,metadata
    return root/metadata['known_grid']['file'],metadata

def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))

def segment_distance(p, a, b):
    p, a, b = np.array(p), np.array(a), np.array(b)
    d = b-a
    t = np.clip(np.dot(p-a,d)/max(1e-12,np.dot(d,d)),0,1)
    return float(np.linalg.norm(p-a-t*d))

def execution_points(points, spacing=1.5):
    result = [list(points[0])]
    for a,b in zip(points[:-1],points[1:]):
        n = max(1,math.ceil(math.dist(a,b)/spacing))
        result.extend([[x+(y-x)*i/n for x,y in zip(a,b)] for i in range(1,n+1)])
    return result

def advance_setpoint(point,target,actual,dt,speed=.6,max_lead=.6,vertical_speed=.4):
    """Bound trajectory speed in simulation time and position lead."""
    delta=np.asarray(target)-np.asarray(point);length=float(np.linalg.norm(delta))
    if length<1e-9:return list(target)
    duration=max(length/speed,abs(delta[2])/vertical_speed)
    candidate=np.asarray(point)+delta*min(1.,max(0.,min(dt,.2))/duration)
    return list(candidate) if np.linalg.norm(candidate-np.asarray(actual))<=max_lead else list(point)


def target_coordinates(data, platform, height_limits=(1.2, 9.3)):
    target=[float(data['x']),float(data['y']),.5 if platform=='dog' else float(data.get('z',6.))]
    if not all(math.isfinite(v) for v in target):raise ValueError('invalid coordinate')
    if platform=='drone' and not height_limits[0]<=target[2]<=height_limits[1]:
        raise ValueError(f'goal: flight height must be between {height_limits[0]:g} and {height_limits[1]:g} m; landing is not a navigation goal')
    return target


class FlightWatchdog:
    """Track motion deadlines on the same clock as the flight trajectory."""

    def __init__(self, sim_time, pose):
        self.started_at = sim_time
        self.reset_progress(sim_time, pose)

    def reset_progress(self, sim_time, pose):
        self.progress_at = sim_time
        self.progress_pose = list(pose)

    def check_duration(self, sim_time, route_length, speed):
        if sim_time - self.started_at > max(180., route_length / speed * 2.5 + 60.):
            raise ValueError("flight timeout")

    def check_progress(self, sim_time, pose):
        if math.dist(pose, self.progress_pose) > .15:
            self.reset_progress(sim_time, pose)
        if sim_time - self.progress_at > 30.:
            raise ValueError("flight stopped making progress")


class FlightTrajectory:
    """Rest-to-rest trapezoids along checked straight segments, in sim time.

    Pausing the virtual clock when tracking lead grows preserves the same
    checked segment. No corner cutting or online replanning is performed.
    """
    def __init__(self, point, speed=.6, vertical_speed=.4, acceleration=.35):
        self.point=list(point);self.origin=list(point);self.target=None
        self.speed=speed;self.vertical_speed=vertical_speed;self.acceleration=acceleration
        self.elapsed=0.;self.done=True

    def tick(self,target,actual,dt,max_lead=.6):
        if self.target!=list(target):
            if not self.done:raise ValueError('trajectory corner changed before stop')
            self.origin=list(self.point);self.target=list(target);self.elapsed=0.;self.done=False
        delta=np.array(target)-self.origin;length=float(np.linalg.norm(delta))
        if length<1e-9:self.point=list(target);self.done=True;return self.point
        vmax=min(self.speed,self.vertical_speed*length/max(abs(delta[2]),1e-12))
        a=self.acceleration;ta=min(vmax/a,math.sqrt(length/a));v=a*ta
        tc=max(0.,(length-a*ta*ta)/v);total=2*ta+tc
        t=min(total,self.elapsed+max(0.,min(dt,.2)))
        if t<ta:distance=.5*a*t*t
        elif t<ta+tc:distance=.5*a*ta*ta+v*(t-ta)
        else:distance=length-.5*a*(total-t)**2
        candidate=(np.array(self.origin)+delta*distance/length).tolist()
        if math.dist(candidate,actual)<=max_lead:
            self.point=candidate;self.elapsed=t;self.done=t>=total
        return list(self.point)

class GridMap:
    origin = ORIGIN
    shape = SHAPE
    cell = CELL

    @property
    def flight_layers(self):
        return range(4, self.shape[2] - 4)

    @property
    def height_limits(self):
        return (1.2, round((self.shape[2] - 5) * self.cell, 3))

    def __init__(self, filename, platform):
        suffix = '_known_0p3.bin'
        sidecar = Path(str(filename)[:-len(suffix)] + '_metadata.json') if str(filename).endswith(suffix) else None
        metadata = json.loads(sidecar.read_text(encoding='utf-8')) if sidecar and sidecar.exists() else None
        if metadata and all(k in metadata for k in ('origin','shape','cell_m')):
            origin, self.shape = grid_geometry(metadata)
            self.origin = np.asarray(origin)
        self.ground_collision = (metadata or {}).get('ground_collision', '/ground/link/ground_collision')
        raw = Path(filename).read_bytes()
        if len(raw) != math.prod(self.shape):
            raise ValueError("map size does not match 0.3 m map contract")
        self.states = np.frombuffer(raw,dtype=np.uint8).reshape(self.shape)
        if not np.isin(self.states,[0,1,2]).all():
            raise ValueError("invalid map state")
        self.map_id = hashlib.sha256(raw).hexdigest()
        self.known_grid_id = self.map_id
        self.platform = platform
        self.radius = .65 if platform == "dog" else .95
        self.blocked = inflate(self.states != 1,self.radius,self.cell,
                               vertical_radius=.3 if platform == "dog" else None)
        self.physical = inflate(self.states != 1,.35 if platform == "dog" else .65,
                                self.cell,vertical_radius=.3 if platform == "dog" else None)
        if platform=='drone':
            # Route centres remain in [1.35,9.45] m; ordinary exact goals
            # use [1.2,9.3] m. No route may skim the ground or map ceiling.
            self.blocked[:, :, :self.flight_layers.start] = True
            self.blocked[:, :, self.flight_layers.stop:] = True
        self.ground_states=None
        self.ground_projection_id=None
        self.safety_guard=None
        ground_file=Path(str(filename).replace('_known_0p3.bin','_ground_0p3.bin'))
        if ground_file!=Path(filename) and ground_file.exists():
            ground=np.frombuffer(ground_file.read_bytes(),dtype=np.uint8)
            if len(ground)!=self.shape[0]*self.shape[1] or not np.isin(ground,[0,1,2]).all():
                raise ValueError('invalid ground-band grid')
            self.ground_states=ground.reshape(self.shape[:2])
            self.ground_projection_id=hashlib.sha256(ground.tobytes()).hexdigest()
            if platform=='dog':
                self.blocked[:]=True;self.physical[:]=True
                for mask,radius in ((self.blocked,.65),(self.physical,.35)):
                    mask[:,:,1]=inflate((self.ground_states!=1)[:,:,None],radius,self.cell,vertical_radius=0)[:,:,0]
        if metadata:
            guard_id=metadata.get('safety_guard_sha256')
            if guard_id:
                guard_path=Path(str(filename)[:-len(suffix)]+'_safety_guard.npz')
                if hashlib.sha256(guard_path.read_bytes()).hexdigest()!=guard_id:
                    raise ValueError('candidate safety guard changed since validation')
                if self.known_grid_id!=metadata['known_sha256'] or self.ground_projection_id!=metadata['ground_sha256']:
                    raise ValueError('candidate grid does not match safety metadata')
                with np.load(guard_path,allow_pickle=False) as guard:
                    data=guard['dog' if platform=='dog' else 'drone']
                    expected=self.shape[:2] if platform=='dog' else self.shape
                    if data.shape!=expected or not np.isin(data,[0,1]).all():raise ValueError('invalid safety guard')
                    if platform=='dog':
                        self.safety_guard=np.zeros(self.shape,dtype=bool);self.safety_guard[:,:,1]=data.astype(bool)
                    else:self.safety_guard=data.astype(bool)
                self.blocked |= self.safety_guard;self.physical |= self.safety_guard
                contract='uav-dog-geometry-v1:'+':'.join((self.known_grid_id,self.ground_projection_id,guard_id,metadata['world_sha256']))
                if metadata.get('grid_contract') == 2:
                    grid_layout = json.dumps([self.origin.tolist(), self.shape, self.cell], separators=(',', ':'))
                    contract = 'uav-dog-geometry-v2:' + contract + ':' + grid_layout
                self.map_id=hashlib.sha256(contract.encode()).hexdigest()

    def index(self, point):
        return tuple(np.floor((np.asarray(point)-self.origin)/self.cell).astype(int))

    def valid_index(self, i):
        return all(0 <= j < n for j,n in zip(i,self.shape))

    def safe(self, point, physical=False):
        i = self.index(point)
        return self.valid_index(i) and not (self.physical if physical else self.blocked)[i]

    def check(self, point, label):
        if len(point)!=3 or not all(math.isfinite(v) for v in point):
            raise ValueError(f"{label}: invalid coordinate")
        i = self.index(point)
        if not self.valid_index(i):
            raise ValueError(f"{label}: outside map")
        state=self.ground_states[i[:2]] if getattr(self,'ground_states',None) is not None and i[2]==1 else self.states[i]
        if state!=1:
            raise ValueError(f"{label}: {'unknown' if state==0 else 'occupied'}")
        if self.blocked[i]:
            raise ValueError(f"{label}: insufficient clearance")
        return i

    def check_segments(self, points, physical=False):
        for a,b in zip(points[:-1],points[1:]):
            if not self.line_free(a,b,self.physical if physical else self.blocked):
                raise ValueError("route or exact endpoint leaves observed-free clearance")

    def check_takeoff(self, xy, top=2.7):
        if self.ground_states is None:
            self.check_segments([[*xy,.8],[*xy,top]],physical=True);return
        # The sphere clearance model intersects the floor during launch.
        # Verify the ENTIRE low launch column separately, excluding only the
        # floor band below 15 cm, with 30 cm horizontal tracking reserve.
        lo=self.index([xy[0]-.95,xy[1]-.95,0]);hi=self.index([xy[0]+.95,xy[1]+.95,top+.65])
        if not self.valid_index(lo) or not self.valid_index(hi):raise ValueError('takeoff column outside map')
        area=(slice(lo[0],hi[0]+1),slice(lo[1],hi[1]+1))
        if np.any(self.ground_states[area]!=1) or np.any(self.states[area+(slice(1,hi[2]+1),)]!=1):
            raise ValueError('takeoff column contains occupied or unknown volume')

    def line_free(self,a,b,blocked):
        """Continuous-endpoint supercover; includes every touched edge cell."""
        a=(np.array(a)-self.origin)/self.cell;b=(np.array(b)-self.origin)/self.cell
        cur=np.floor(a).astype(int).tolist();end=np.floor(b).astype(int).tolist()
        delta=b-a;step=[int(v>0)-int(v<0) for v in delta]
        tmax=[((cur[i]+(1 if step[i]>0 else 0)-a[i])/delta[i]) if step[i] else math.inf for i in range(3)]
        tdelta=[abs(1/v) if v else math.inf for v in delta]
        def free(index):return self.valid_index(index) and not blocked[tuple(index)]
        if not free(cur) or not free(end):return False
        while cur!=end:
            boundary=min(tmax)
            if boundary>1+1e-10:return False
            axes=[i for i,v in enumerate(tmax) if abs(v-boundary)<=1e-10 and cur[i]!=end[i]]
            if not axes:return False
            for count in range(1,len(axes)+1):
                for subset in itertools.combinations(axes,count):
                    neighbour=cur.copy()
                    for i in subset:neighbour[i]+=step[i]
                    if not free(neighbour):return False
            for i in axes:cur[i]+=step[i];tmax[i]+=tdelta[i]
        return True

    def plan(self, start, target, cancel=None, timeout=25, obstacles=()):
        deadline = time.monotonic()+timeout
        stop = lambda: time.monotonic()>deadline or (cancel is not None and cancel.is_set())
        si,gi = self.check(start,"start"),self.check(target,"goal")
        blocked = self.blocked
        if obstacles:
            blocked = blocked.copy()
            # The other vehicle is stationary while the mission lease is
            # held. Rasterize its body plus both-vehicle tracking clearance.
            for centre,radius in obstacles:
                lo=np.maximum(0,np.floor((np.array(centre)-radius-self.origin)/self.cell).astype(int)-1)
                hi=np.minimum(self.shape,np.ceil((np.array(centre)+radius-self.origin)/self.cell).astype(int)+1)
                if np.any(hi<=lo): continue
                coords=np.ogrid[tuple(slice(int(a),int(b)) for a,b in zip(lo,hi))]
                mask=sum((self.origin[i]+(coords[i]+.5)*self.cell-centre[i])**2 for i in range(3)) <= (radius+self.cell*math.sqrt(3)/2)**2
                region=tuple(slice(int(a),int(b)) for a,b in zip(lo,hi))
                blocked[region] |= mask
            if blocked[si] or blocked[gi]: raise ValueError("start or goal too close to the other robot")
        if stop():raise ValueError('planning cancelled or timed out')
        if self.line_free(start,target,blocked):
            if stop():raise ValueError('planning cancelled or timed out')
            return [list(start),list(target)]
        if self.platform=='drone':
            # Checked continuous segments and horizontal-layer searches avoid
            # spending the 3D search budget on large, mostly open volumes.
            # Every ascent, descent and corner connection uses the SAME mask.
            levels=sorted(self.flight_layers,key=lambda k:abs((k+.5)*self.cell-start[2])+abs((k+.5)*self.cell-target[2]))
            columns=[];candidates=[]
            for k in levels:
                if stop():raise ValueError('planning cancelled or timed out')
                z=(k+.5)*self.cell;a=[start[0],start[1],z];b=[target[0],target[1],z]
                if not self.line_free(start,a,blocked) or not self.line_free(b,target,blocked):continue
                columns.append((k,a,b))
                if self.line_free(a,b,blocked):candidates.append([list(start),a,b,list(target)])
            if candidates:
                route=min(candidates,key=lambda p:sum(math.dist(a,b) for a,b in zip(p[:-1],p[1:])))
                return self.shorten_checked(route,blocked,stop)
            for k,a,b in columns[:4]:
                route,reason=plan_3d.astar(blocked[:,:,k:k+1],(si[0],si[1],0),(gi[0],gi[1],0),self.cell,
                                          ground=True,should_stop=stop)
                if route is None:continue
                route=simplify_grid_path(route,blocked[:,:,k:k+1],should_stop=stop)
                points=[list(start),a]+[[self.origin[0]+(i+.5)*self.cell,self.origin[1]+(j+.5)*self.cell,(k+.5)*self.cell] for i,j,_ in route]+[b,list(target)]
                if all(self.line_free(u,v,blocked) for u,v in zip(points[:-1],points[1:])):
                    return self.shorten_checked(points,blocked,stop)
        indices,reason = plan_3d.astar(blocked,si,gi,self.cell,
                                     ground=self.platform=="dog",should_stop=stop)
        if indices is None:
            raise ValueError(str(reason))
        if stop():
            raise ValueError("planning cancelled or timed out")
        if self.platform in ("dog","drone"):
            indices = simplify_grid_path(indices,blocked,should_stop=stop)
        else:
            kept = [indices[0]]
            for i in range(1,len(indices)-1):
                a,b,c = np.array(indices[i-1]),np.array(indices[i]),np.array(indices[i+1])
                if np.any(b-a != c-b): kept.append(indices[i])
            if len(indices)>1: kept.append(indices[-1])
            indices = kept
        path = [(self.origin+(np.asarray(i)+.5)*self.cell).tolist() for i in indices]
        # Exact endpoints and subcell connections are checked, not snapped.
        path = [list(start)]+path+[list(target)]
        # Cell centres near the actual start/goal are not real corners. A
        # 10 cm quantization kink otherwise creates needless turn/reverse
        # pulses. Remove it only when the exact connecting line is checked.
        if len(path)>2 and math.dist(path[0],path[1])<.45 and self.line_free(path[0],path[2],blocked):
            del path[1]
        if len(path)>2 and math.dist(path[-1],path[-2])<.45 and self.line_free(path[-3],path[-1],blocked):
            del path[-2]
        self.check_segments(path)
        for a,b in zip(path[:-1],path[1:]):
            if not self.line_free(a,b,blocked):
                raise ValueError("exact route connection intersects the other robot clearance")
        if stop(): raise ValueError("planning cancelled or timed out")
        return path

    def shorten_checked(self,points,blocked,stop=lambda:False):
        result=[list(points[0])];i=0
        while i<len(points)-1:
            if stop():raise ValueError('planning cancelled or timed out')
            j=len(points)-1
            while j>i+1 and not self.line_free(points[i],points[j],blocked):j-=1
            if math.dist(result[-1],points[j])>1e-9:result.append(list(points[j]))
            i=j
        return result

    def view(self, z):
        k = int(self.index([0,0,z])[2])
        if not 0<=k<self.shape[2]: raise ValueError("height outside map")
        raw=self.states[:,:,k]
        clearance_available=self.platform!='dog' or k==1
        ground_view=self.platform=='dog' and k==1 and self.ground_states is not None
        shown=self.ground_states if ground_view else raw
        layer_kind='ground_band' if ground_view else 'voxel_slice' if clearance_available else 'unavailable'
        same_occ=inflate((shown==2)[:,:,None],.35 if self.platform=='dog' else .65,self.cell,vertical_radius=0)[:,:,0]
        same_unknown=inflate((shown==0)[:,:,None],.35 if self.platform=='dog' else .65,self.cell,vertical_radius=0)[:,:,0]
        # Exclusive display reasons on raw free cells: body, unknown in this
        # slice, other-height/boundary body clearance, tracking reserve.
        reason=np.zeros(raw.shape,dtype=np.uint8)
        reason[(shown==1)&self.blocked[:,:,k]]=4
        reason[(shown==1)&self.physical[:,:,k]]=3
        reason[(shown==1)&self.physical[:,:,k]&same_unknown]=2
        reason[(shown==1)&self.physical[:,:,k]&same_occ]=1
        if getattr(self,'safety_guard',None) is not None:
            reason[(shown==1)&self.safety_guard[:,:,k]]=5
        if not clearance_available:reason[:]=0
        return {"map_id":self.map_id,"known_grid_id":getattr(self,'known_grid_id',self.map_id),"map_source":getattr(self,'map_source','sensor_octomap'),"frame":"map","cell":self.cell,
                "origin":self.origin.tolist(),"width":self.shape[0],"height":self.shape[1],
                "grid_shape":list(self.shape),"height_limits_m":self.height_limits,
                "platform":self.platform,"slice_index":k,"slice_bounds":[k*self.cell,(k+1)*self.cell],
                "ground_projection_id":self.ground_projection_id,
                "clearance_available":clearance_available,
                "planning_layer_kind":layer_kind,
                "planning_layer_bounds_m":[.15,.90] if ground_view else [k*self.cell,(k+1)*self.cell] if clearance_available else None,
                "planning_states":shown.T.ravel().tolist(),
                "ground_band_m":[.15,.90] if getattr(self,'ground_states',None) is not None else None,
                "slice_center":(k+.5)*self.cell,"planning_radius":self.radius,
                "physical_radius":.35 if self.platform=='dog' else .65,
                "reason_labels":{"1":"机体净空：本层障碍","2":"机体净空：本层未知",
                                 "3":"机体净空：地图边界" if ground_view else "机体净空：其他高度或地图边界","4":"跟踪与规划余量",
                                 "5":"网格内物理净空不足或尚未证明安全"},
                "reasons":reason.T.ravel().tolist(),
                "z":z,"states":self.states[:,:,k].T.ravel().tolist(),
                "blocked":(self.blocked[:,:,k] if clearance_available else np.zeros(raw.shape,bool)).T.ravel().astype(int).tolist()}

@dataclass(frozen=True)
class DogFeedback:
    """Odometry, gait state and Gazebo foot reaction magnitudes in newtons."""
    speed: float
    yaw_rate: float
    tilt: float
    wave: tuple | None
    foot_loads: tuple | None

    @property
    def settled(self):
        return (self.speed < .05 and abs(self.yaw_rate) < .12 and self.tilt < .13
                and (self.wave is None or self.wave == (0., 1., 1., 1., 1.))
                and (self.foot_loads is None or min(self.foot_loads) >= 6.))


class DogMotion:
    """Follow planner segments and gate pivots and stops on measured support."""
    def __init__(self,path,target,now,speed=.30,yaw_speed=.10):
        self.speed, self.yaw_speed = min(speed, .30), min(yaw_speed, .10)
        self.target = list(target[:2])
        self.points = []
        for point in [*path[:-1], target]:
            if not self.points or math.dist(point[:2], self.points[-1]) > 1e-6:
                self.points.append(list(point[:2]))
        self.index = 1 if len(self.points)>1 else 0
        self.phase = "brake"
        self.stable_since = None
        self.turn_until = now
        self.turn_direction = 0.
        self.steering = False
        self.settle_at = None
        self.progress_at,self.progress_pose = now,None
        length = sum(math.dist(a,b) for a,b in zip(self.points[:-1],self.points[1:]))
        self.deadline = now + max(120., length / .08 + len(self.points) * 50.)

    def tick(self,pose,now,feedback):
        if now>self.deadline: raise ValueError("navigation timeout")
        x,y,yaw = pose
        position = [x, y]
        if self.progress_pose is None or math.dist(position,self.progress_pose[:2])>.05 or abs(wrap(yaw-self.progress_pose[2]))>.05:
            self.progress_pose,self.progress_at = list(pose),now
        if now-self.progress_at>30: raise ValueError("robot stopped making progress")
        if self.settle_at is not None:
            stable = self.confirm_support(now, feedback)
            if stable < .4 or now - self.settle_at < 2.:
                return 0., 0., False
            if math.dist(position,self.target)>=.35: raise ValueError("settled goal error exceeds 0.35 m")
            return 0., 0., True

        point = self.points[self.index]
        final = self.index == len(self.points)-1
        distance = math.dist(position, point)
        if distance < (.22 if final else .13):
            self.phase, self.stable_since = "brake", None
            self.steering = False
            if final:
                self.settle_at = now
                self.confirm_support(now, feedback)
            else:
                self.index += 1
            return 0., 0., False

        aim = self.lookahead(position, point)
        error = wrap(math.atan2(aim[1]-y, aim[0]-x) - yaw)
        if self.phase == "turn":
            if (now < self.turn_until and feedback.tilt < .15 and
                    abs(error) > .08 and error * self.turn_direction > 0):
                return 0., -self.turn_direction * self.yaw_speed, False
            self.phase, self.stable_since = "brake", None
            return 0., 0., False

        if self.phase == "brake":
            if self.confirm_support(now, feedback) < .35:
                return 0., 0., False
            if abs(error) > .14:
                # End each pivot with a new support check before turning again.
                self.phase, self.turn_until = "turn", now + .40
                self.turn_direction = math.copysign(1., error)
                return 0., -self.turn_direction * self.yaw_speed, False
            self.phase = "drive"

        if abs(error) > .38 or feedback.tilt >= .16:
            self.phase, self.stable_since = "brake", None
            self.steering = False
            return 0., 0., False

        self.steering = abs(error) > (.026 if self.steering else .055)
        if self.steering:
            # Go2 fades yaw at walking speed, and Inputs.rx reverses map yaw.
            rate = max(-self.yaw_speed, min(self.yaw_speed, .9*error - .15*feedback.yaw_rate))
            return min(.08, self.speed), -rate, False
        speed = min(self.speed, max(.08, .42*distance))
        return speed, 0., False

    def confirm_support(self, now, feedback):
        if not feedback.settled:
            self.stable_since = None
            return 0.
        if self.stable_since is None:
            self.stable_since = now
        return now - self.stable_since

    def lookahead(self, position, point):
        if self.index == 0:
            return point
        start = self.points[self.index-1]
        length = math.dist(start, point)
        direction = [(b-a)/length for a,b in zip(start, point)]
        along = sum((p-a)*d for p,a,d in zip(position, start, direction))
        ahead = min(length, max(0., along) + 1.5)
        return [a + ahead*d for a,d in zip(start, direction)]

    def deviation(self,pose):
        return min((segment_distance(pose[:2],a,b) for a,b in zip(self.points[:-1],self.points[1:])),default=0.)
