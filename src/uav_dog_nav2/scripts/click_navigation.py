#!/usr/bin/env python3
"""Persistent simulation-only click navigation with HTTP, RViz and ROS Action."""
import argparse
import collections
import concurrent.futures
import copy
import fcntl
from functools import partial
import json
import math
import os
import signal
import subprocess
from pathlib import Path
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, parse_qs


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=str(Path(__file__).resolve().parents[3]))
    parser.add_argument("--platform", choices=["dog", "drone"], default="dog")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--log-dir", type=Path)
    parser.add_argument("--known-grid", default=None,help='explicit test map; default validates config/static_navigation_map.json')
    parser.add_argument("--map-manifest", type=Path)
    parser.add_argument("--origin-x", type=float, default=-4.)
    parser.add_argument("--origin-y", type=float, default=-6.)
    parser.add_argument("--origin-z", type=float, default=-.013)
    parser.add_argument("--require-ground-truth", action="store_true")
    parser.add_argument("--shared-world", action="store_true")
    parser.add_argument("--robot-id")
    parser.add_argument("--px4-namespace", default="")
    parser.add_argument("--px4-system-id", type=int, default=1)
    parser.add_argument("--model-name", default="x500_0")
    parser.add_argument("--peer", action="append", default=[], metavar="ID=/ODOMETRY_TOPIC")
    parser.add_argument("--fleet-state", action="store_true")
    parser.add_argument("--reservations", type=Path)
    parser.add_argument("--dynamic-source", choices=("off", "sensor", "truth"), default="off")
    parser.add_argument("--static-echo-filter", choices=("auto", "legacy"), default="auto")
    parser.add_argument("--dog-speed", type=float, default=.30)
    parser.add_argument("--dog-yaw-speed", type=float, default=.10)
    parser.add_argument("--drone-speed", type=float, default=.6)
    parser.add_argument("--auto-follow", action="store_true")
    args, ros_args = parser.parse_known_args()
    if not (0<args.dog_speed<=.30 and 0<args.dog_yaw_speed<=.10):
        parser.error("dog speed must be in (0,0.30], yaw speed in (0,0.10]")
    if not 0<args.drone_speed<=1.:
        parser.error("drone trajectory speed must be in (0,1.0]")
    if not 1 <= args.px4_system_id <= 255:
        parser.error("PX4 system ID must be in [1,255]")
    robot_id = args.robot_id or args.platform
    px4_namespace = args.px4_namespace.strip("/")
    peer_topics = {}
    for peer in args.peer:
        peer_id, separator, topic = peer.partition("=")
        if (not args.shared_world or not separator or not peer_id or
                peer_id == robot_id or peer_id in peer_topics or
                not topic.startswith("/") or topic in peer_topics.values()):
            parser.error("each shared-world peer requires a unique ID and absolute odometry topic")
        peer_topics[peer_id] = topic
    if args.shared_world and not peer_topics:
        peer_topics = {"drone": "/px4/ground_truth/odometry"} if args.platform == "dog" else {"dog": "/odom"}
    if args.fleet_state and not args.peer:
        parser.error("fleet state requires explicit shared-world peers")
    if args.reservations and (not args.fleet_state or (args.platform == "drone" and not args.require_ground_truth)):
        parser.error("fleet reservations require fleet state and drone ground truth")
    fmu = f"/{px4_namespace}/fmu" if px4_namespace else "/fmu"
    truth_topic = f"/{px4_namespace or 'px4'}/ground_truth/odometry"
    root = Path(args.root).resolve()
    sys.path.insert(0, str(root/"scripts"))
    from click_nav_core import (GridMap, DogFeedback, DogMotion, FlightTrajectory, FlightWatchdog, TERMINAL,
                                segment_distance, target_coordinates, resolve_navigation_grid)
    from fleet_state import PeerState, STATE_PERIOD_S, obstacle_summary, state_topic, trajectory_preview
    from fleet_coordination import (GUARD_HOLD_LIMIT_S, QUEUE_LIMIT_S, TRACKING_LIMIT_M, FlightReservation,
                                    ReservationBusy, Reservations, body_radius, timed_gap)
    from dynamic_navigation import (MAX_WAIT_S, REPLAN_AFTER_S, REPLAN_BUDGET_S, RESUME_CLEAR_S, SENSOR_TIMEOUT_S,
                                    ObstacleLayer, corridor, latest_pose_at, route_conflicts,
                                    scan_points, sensor_points_in_map)
    from navigation_workers import LatestFrame, Timing
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.action import ActionServer, GoalResponse, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from control_input_msgs.msg import Inputs
    from geometry_msgs.msg import PointStamped, PoseStamped
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
    from nav2_msgs.action import NavigateToPose
    from std_msgs.msg import String, Float64MultiArray
    from std_srvs.srv import Trigger

    # Hold an OS lock for the process lifetime; never allow two navigation
    # owners in the same ROS domain, even on different HTTP ports/platforms.
    control_id = px4_namespace.replace("/", "_") if args.platform == "drone" and px4_namespace else args.platform
    lockfile = open(f"/tmp/uav_dog_click_nav_{os.environ.get('ROS_DOMAIN_ID','0')}_{control_id}.lock", "w")
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    grid_file,map_metadata=resolve_navigation_grid(root,args.known_grid,manifest_path=args.map_manifest)
    grid = GridMap(grid_file, args.platform)
    grid.map_source=(map_metadata or {}).get('map_source', 'sensor_octomap' if not args.known_grid else 'unverified_override')
    static_geometry = None
    if args.dynamic_source == "sensor" and args.static_echo_filter == "auto" and grid.map_source == "gazebo_collision":
        from static_sensor_geometry import StaticSensorGeometry

        world = map_metadata["world"]
        # Use the same world already verified by resolve_navigation_grid().
        # The initial tolerance is smaller than a single navigation voxel.
        static_geometry = StaticSensorGeometry(root / (world["file"] if isinstance(world, dict) else world), .05)
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)

    class Navigation(Node):
        def __init__(self):
            super().__init__("click_navigation_"+robot_id)
            self.lock = threading.RLock()
            self.timing = Timing()
            self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
            self.future = None
            self.cancel_event = threading.Event()
            self.pose = None
            self.pose_seen = self.fsm_seen = self.status_seen = self.truth_seen = 0.
            self.status_sim_ns = 0
            self.fsm = None
            self.tilt = self.peak_tilt = 0.
            self.dog_speed = math.inf
            self.yaw_rate = 0.
            self.dog_wave = self.dog_foot_loads = None
            self.truth = self.status = None
            self.task = None
            self.peer_poses = {}
            self.peer_seen = {}
            self.peer_odom_stamp = {}
            self.fleet_peers = {peer_id: PeerState(peer_id, grid.map_id) for peer_id in peer_topics} if args.fleet_state else {}
            self.fleet_session = uuid.uuid4().hex
            self.reservations = Reservations(args.reservations, robot_id, self.fleet_session) if args.reservations else None
            self.reserved_route = None
            self.flight_reservation = None
            self.next_prefix_check = 0.
            self.reservation_registered = False
            self.control_stop_verified = False
            self.submitted_for_admission = 0.
            self.next_admission = 0.
            self.coordination_hold_since = None
            self.coordination_clear_at = None
            self.next_coordination_check = 0.
            self.fleet_seq = 0
            self.fleet_sample = None
            self.fleet_stop = threading.Event()
            self.dynamic = (ObstacleLayer(grid, args.dynamic_source, static_geometry=static_geometry)
                            if args.dynamic_source != "off" else None)
            self.sensor_poses = collections.deque(maxlen=40)
            self.wait_started = self.clear_started = None
            self.replan_future = self.replan_cancel = None
            self.next_replan = 0.
            self.mission_lock = open(f"/tmp/uav_dog_click_mission_{os.environ.get('ROS_DOMAIN_ID','0')}.lock","w")
            self.owns_mission = False
            self.history = collections.deque(maxlen=30)
            self.results = collections.OrderedDict()
            self.motion = None
            self.stop_until = 0.
            self.stop_requested_at = 0.
            self.stop_sim_started = 0.
            self.stop_pose = None
            self.stop_samples = collections.deque(maxlen=30)
            self.stop_stable_since = None
            self.stopped_state = "cancelled"
            self.blocked_reason = ""
            self.logdir = args.log_dir or root/"test_artifacts"/"click_navigation"/time.strftime("%Y%m%d_%H%M%S")
            self.logdir.mkdir(parents=True, exist_ok=True)
            self.trace_file = None
            self.last_trace = 0.
            self.init_until = 0.
            self.init_command = 0
            self.init_stage = "wait"
            self.init_started = time.monotonic()
            self.stream_enabled = False
            self.stream_target = None
            self.last_command = 0.
            self.ever_offboard = False
            self.reached_at = None
            self.offboard_setup_started = 0.
            self.waypoint_index = 0
            self.flight_path = []
            self.flight_watchdog = None
            self.heartbeat_stop = threading.Event()
            self.stream_count=0;self.stream_max_gap=0.;self.last_stream_sent=0.
            prefix = "/"+robot_id if args.shared_world else ""
            self.pub_status = self.create_publisher(String, prefix+"/click_navigation/status", 10)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pub_path = self.create_publisher(RosPath, prefix+"/click_navigation/path", latched)
            self.pub_pose = self.create_publisher(PoseStamped, prefix+"/click_navigation/pose", 10)
            self.pub_map = self.create_publisher(OccupancyGrid, prefix+"/click_navigation/map", latched)
            view = grid.view(.5 if args.platform=="dog" else 6.)
            map_msg = OccupancyGrid();map_msg.header.frame_id="map"
            map_msg.info.resolution=grid.cell;map_msg.info.width=view["width"];map_msg.info.height=view["height"]
            map_msg.info.origin.position.x=float(grid.origin[0]);map_msg.info.origin.position.y=float(grid.origin[1])
            map_msg.info.origin.orientation.w=1.
            map_msg.data=[-1 if v==0 else 100 if v==2 else 0 for v in view["states"]]
            self.pub_map.publish(map_msg)
            self.create_subscription(PointStamped, prefix+"/clicked_point", self.clicked, 10)
            self.create_subscription(PoseStamped, prefix+"/goal_pose", self.goal_pose, 10)
            self.create_service(Trigger, prefix+"/click_navigation/execute", self.execute_service)
            self.create_service(Trigger, prefix+"/click_navigation/cancel", self.cancel_service)
            if args.platform == "dog":
                self.dog_pub = self.create_publisher(Inputs, "/control_input", 10)
                self.create_subscription(Odometry, "/odom", self.odom, 10)
                self.create_subscription(Float64MultiArray, "/trot_state", self.trot, 10)
            else:
                from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
                self.PX4Status, self.PX4Command = VehicleStatus, VehicleCommand
                self.OffboardMode, self.Setpoint = OffboardControlMode, TrajectorySetpoint
                self.px4_origin = [args.origin_x,args.origin_y,args.origin_z]
                self.offboard_pub = self.create_publisher(OffboardControlMode, f"{fmu}/in/offboard_control_mode", 10)
                self.setpoint_pub = self.create_publisher(TrajectorySetpoint, f"{fmu}/in/trajectory_setpoint", 10)
                self.command_pub = self.create_publisher(VehicleCommand, f"{fmu}/in/vehicle_command", 10)
                qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)
                self.create_subscription(VehicleLocalPosition, f"{fmu}/out/vehicle_local_position_v1", self.local_position, qos)
                self.create_subscription(VehicleStatus, f"{fmu}/out/vehicle_status_v1", self.vehicle_status, qos)
                self.create_subscription(Odometry, truth_topic, self.ground_truth, qos)
                self.heartbeat = threading.Thread(target=self.stream, daemon=True)
                self.heartbeat.start()
            self.action_ids = {}
            other_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            perception_callbacks = ReentrantCallbackGroup()
            for peer_id, topic in peer_topics.items():
                self.create_subscription(
                    Odometry, topic, partial(self.other_robot, peer_id), other_qos,
                    callback_group=perception_callbacks,
                )
            self.action = ActionServer(self, NavigateToPose, prefix+"/click_navigation/navigate_to_pose",
                execute_callback=self.action_execute, goal_callback=self.action_goal,
                cancel_callback=self.action_cancel, callback_group=ReentrantCallbackGroup())
            # Watchdogs must still run if Gazebo /clock pauses or disappears.
            self.wall_clock=Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(.05, self.tick, clock=self.wall_clock)
            self.create_timer(.25, self.publish_status, clock=self.wall_clock)
            if args.dynamic_source == "truth":
                self.create_subscription(Odometry, "/stage3/obstacle/odometry", self.dynamic_truth, other_qos,
                                         callback_group=perception_callbacks)
            elif args.dynamic_source == "sensor":
                from sensor_msgs.msg import LaserScan, PointCloud2
                self.sensor_inbox = LatestFrame()
                self.sensor_thread = threading.Thread(target=self.process_sensor_frames, daemon=True)
                self.sensor_thread.start()
                if args.platform == "dog":
                    self.create_subscription(LaserScan, "/scan", self.dynamic_scan, other_qos,
                                             callback_group=perception_callbacks)
                else:
                    self.create_subscription(PointCloud2, f"/{robot_id}/avoidance_lidar/points",
                                             self.dynamic_cloud, other_qos, callback_group=perception_callbacks)
            if args.fleet_state:
                fleet_qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE,
                                       durability=DurabilityPolicy.VOLATILE)
                self.fleet_pub = self.create_publisher(String, state_topic(robot_id), fleet_qos)
                fleet_callbacks = ReentrantCallbackGroup()
                for peer_id in self.fleet_peers:
                    self.create_subscription(String, state_topic(peer_id),
                                             partial(self.receive_fleet_state, peer_id), fleet_qos,
                                             callback_group=fleet_callbacks)
                self.fleet_thread = threading.Thread(target=self.broadcast_fleet_state, daemon=True)
                self.fleet_thread.start()

        def receive_fleet_state(self, peer_id, msg):
            with self.lock:
                self.fleet_peers[peer_id].receive(msg.data, time.time_ns(), time.monotonic())

        def sample_fleet_pose(self, msg, point):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= 0 or not all(math.isfinite(value) for value in point):
                return
            velocity = [0., 0., 0.]
            previous = self.fleet_sample
            if previous:
                dt = (stamp - previous[0]) / 1e9
                if dt <= 0:
                    return
                velocity = [(a - b) / dt for a, b in zip(point, previous[1])]
            self.fleet_sample = (stamp, point, velocity, time.monotonic(), time.time_ns())

        def broadcast_fleet_state(self):
            while not self.fleet_stop.wait(STATE_PERIOD_S):
                try:
                    self.publish_fleet_state()
                except (RuntimeError, ValueError):
                    if not self.fleet_stop.is_set():
                        self.get_logger().error("Fleet state publication failed")

        def publish_fleet_state(self):
            with self.lock:
                sample = self.fleet_sample
                if sample is None or time.monotonic() - sample[3] >= 4 * STATE_PERIOD_S:
                    return
                stamp, pose, velocity, _, sampled_ns = sample
                state = self.task["state"] if self.task else "idle"
                moving = (state == "executing" and self.task.get("dynamic_phase", "clear") == "clear"
                          and self.task.get("coordination", {}).get("phase") != "holding")
                waypoints = []
                if args.platform == "dog":
                    speed = vertical_speed = args.dog_speed
                    mode = {"fsm": self.fsm}
                    if moving and self.motion and self.motion.settle_at is None:
                        waypoints = [[*xy, pose[2]] for xy in self.motion.points[self.motion.index:]]
                else:
                    speed, vertical_speed = args.drone_speed, .4
                    mode = {"nav_state": self.status.nav_state if self.status else None,
                            "arming_state": self.status.arming_state if self.status else None}
                    if moving:
                        waypoints = self.flight_path[self.waypoint_index:]
                self.fleet_seq += 1
                packet = {
                    "version": 1, "robot_id": robot_id, "platform": args.platform, "frame_id": "map",
                    "map_id": grid.map_id, "session_id": self.fleet_session, "seq": self.fleet_seq,
                    "sim_stamp_ns": stamp, "sampled_ns": sampled_ns, "pose": pose,
                    "velocity": velocity, "state": state, "mode": mode,
                    "task_id": self.task["id"] if self.task else None,
                    "trajectory": trajectory_preview(pose, waypoints, speed, vertical_speed),
                    "obstacles": obstacle_summary(grid, pose), "sent_ns": time.time_ns(),
                }
            self.fleet_pub.publish(String(data=json.dumps(packet, allow_nan=False, separators=(",", ":"))))

        def fleet_fault(self, now):
            for peer_id, peer in self.fleet_peers.items():
                if not peer.fresh(now):
                    return f"fleet state missing or stale ({peer_id})"
            return ""

        def dynamic_fault(self, now):
            return "dynamic obstacle input missing or stale" if self.dynamic and not self.dynamic.fresh(now) else ""

        def header_stamp(self, msg):
            return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

        def remember_sensor_pose(self, msg, position, quaternion):
            stamp = self.header_stamp(msg)
            if (stamp > 0 and all(math.isfinite(value) for value in quaternion)
                    and math.hypot(*quaternion) > .1):
                self.sensor_poses.append((stamp, position, quaternion))

        def perception_stamp_valid(self, stamp):
            return (stamp > self.dynamic.last_stamp
                    and abs(self.get_clock().now().nanoseconds - stamp) < 450_000_000)

        def dynamic_truth(self, msg):
            p = msg.pose.pose.position
            point = [p.x, p.y, p.z]
            stamp = self.header_stamp(msg)
            with self.lock:
                if (msg.header.frame_id == "map" and self.perception_stamp_valid(stamp)
                        and all(math.isfinite(value) for value in point)):
                    self.dynamic.update_truth(point, stamp, time.monotonic())

        def dynamic_scan(self, msg):
            if not msg.header.frame_id.endswith(("lidar", "slam_lidar")) or not msg.ranges:
                return
            self.queue_sensor(msg)

        def dynamic_cloud(self, msg):
            if not msg.header.frame_id.endswith("avoidance_lidar") or not msg.width or not msg.height:
                return
            self.queue_sensor(msg)

        def queue_sensor(self, msg):
            result = self.sensor_inbox.put((self.header_stamp(msg), time.monotonic(), msg))
            if result:
                self.timing.count(result)

        def process_sensor_frames(self):
            if args.platform == "drone":
                from sensor_msgs_py import point_cloud2
            while (frame := self.sensor_inbox.take()) is not None:
                stamp, received, msg = frame
                with self.timing.measure_lock(self.lock, "sensor_snapshot"):
                    if not self.perception_stamp_valid(stamp):
                        self.timing.count("sensor_stale")
                        continue
                    transform = latest_pose_at(self.sensor_poses, stamp)
                    if transform is None:
                        self.timing.count("sensor_unmatched_pose")
                        continue
                    peers = tuple(self.peer_geometry(time.monotonic()).values())
                position, quaternion = transform
                started = time.monotonic()
                try:
                    if args.platform == "dog":
                        points, offset = scan_points(msg), [0.28945, 0., .12]
                    else:
                        points = point_cloud2.read_points_numpy(msg, field_names=["x", "y", "z"], skip_nans=True)
                        offset = [0., 0., .38]
                    if static_geometry is None:
                        mapped = sensor_points_in_map(points, position, quaternion, offset)
                        cells = self.dynamic.sensor_cells(mapped, position, peers)
                    else:
                        mapped = sensor_points_in_map(np.vstack(([0., 0., 0.], points)), position, quaternion, offset)
                        cells = self.dynamic.sensor_cells(mapped[1:], position, peers, sensor_origin=mapped[0])
                except (ValueError, AssertionError, KeyError, TypeError):
                    self.timing.count("sensor_invalid")
                    continue
                self.timing.observe("sensor_processing", time.monotonic() - started)
                with self.timing.measure_lock(self.lock, "sensor_commit"):
                    now = time.monotonic()
                    if now - received >= SENSOR_TIMEOUT_S or not self.perception_stamp_valid(stamp):
                        self.timing.count("sensor_stale")
                        continue
                    self.dynamic.commit_sensor(cells, stamp, received)
                    self.timing.observe("sensor_commit_age", now - received)

        def other_robot(self, peer_id, msg):
            p=msg.pose.pose.position
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                return
            with self.lock:
                stamp = self.header_stamp(msg)
                if stamp <= self.peer_odom_stamp.get(peer_id, -1):
                    return
                self.peer_odom_stamp[peer_id] = stamp
                self.peer_poses[peer_id] = [p.x, p.y, .5 if peer_id == "dog" else p.z]
                self.peer_seen[peer_id] = time.monotonic()

        def peer_geometry(self, now):
            positions = {}
            for peer_id in peer_topics:
                if now - self.peer_seen.get(peer_id, -math.inf) < 1.5:
                    positions[peer_id] = self.peer_poses[peer_id]
                    continue
                # The pose from the peer's navigation node is a second DDS
                # path to the same Gazebo measurement with a bounded sample age.
                state = self.fleet_peers.get(peer_id)
                if state and state.fresh(now):
                    x, y, z = state.packet["pose"]
                    positions[peer_id] = [x, y, .5 if peer_id == "dog" else z]
            return positions

        def peer_clearance(self, peer_id):
            return 1.3 if args.platform == "drone" and peer_id != "dog" else 1.

        def peer_obstacles(self):
            obstacles = []
            for peer_id, point in self.peer_geometry(time.monotonic()).items():
                centre = [*point[:2], max(.5, point[2])] if args.platform == "dog" else point
                obstacles.append((centre, self.peer_clearance(peer_id) + .3))
            return obstacles

        def odom(self, msg):
            p,q = msg.pose.pose.position,msg.pose.pose.orientation
            vals = [p.x,p.y,q.x,q.y,q.z,q.w]
            if not all(math.isfinite(v) for v in vals): return
            with self.lock:
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                roll = math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))
                pitch = math.asin(max(-1., min(1.,2*(q.w*q.y-q.z*q.x))))
                self.pose = [p.x,p.y,.5,yaw]  # ground planning slice, not base height
                self.odom_tilt = max(abs(roll),abs(pitch))
                velocity = msg.twist.twist.linear
                speed = math.hypot(velocity.x, velocity.y)
                self.dog_speed = speed if math.isfinite(speed) else math.inf
                self.pose_seen = time.monotonic()
                if args.fleet_state:
                    self.sample_fleet_pose(msg, [p.x, p.y, p.z])
                if args.dynamic_source == "sensor":
                    # The Go2 odometry is planar. The 2D lidar is mounted .12 m
                    # above its trunk; the obstacle layer uses the ground band.
                    self.remember_sensor_pose(msg, [p.x, p.y, .33], [0., 0., math.sin(yaw/2), math.cos(yaw/2)])

        def trot(self,msg):
            if len(msg.data)<5 or not all(math.isfinite(v) for v in msg.data[:5]): return
            with self.lock:
                self.fsm = int(round(msg.data[4]))
                self.tilt = max(abs(msg.data[2]),abs(msg.data[3]))
                self.yaw_rate = msg.data[1]
                self.dog_wave = ((msg.data[6], *msg.data[11:15]) if len(msg.data) >= 15 else None)
                self.dog_foot_loads = (tuple(v if math.isfinite(v) else 0. for v in msg.data[15:19])
                                      if len(msg.data) >= 19 else None)
                self.fsm_seen = time.monotonic()

        def dog_feedback(self):
            return DogFeedback(self.dog_speed, self.yaw_rate, max(self.tilt, getattr(self, "odom_tilt", 0.)),
                               self.dog_wave, self.dog_foot_loads)

        def local_position(self,msg):
            if not (msg.xy_valid and msg.z_valid and all(math.isfinite(v) for v in [msg.x,msg.y,msg.z])): return
            with self.lock:
                self.pose = [args.origin_x+msg.y,args.origin_y+msg.x,args.origin_z-msg.z,0.]
                self.pose_seen = time.monotonic()

        def vehicle_status(self,msg):
            with self.lock:
                self.status,self.status_seen = msg,time.monotonic()
                self.status_sim_ns = self.get_clock().now().nanoseconds

        def px4_status_fresh(self, now):
            if self.status is None:
                return False
            age = now - self.status_seen
            if self.dynamic is None:
                return age < 1.5
            # VehicleStatus cadence follows SITL time. A separate wall cap
            # bounds a lost transport while rendering runs below real time.
            sim_age = self.get_clock().now().nanoseconds - self.status_sim_ns
            return age < 4.5 and 0 <= sim_age < 1_500_000_000

        def ground_truth(self,msg):
            p = msg.pose.pose.position
            if not all(math.isfinite(v) for v in [p.x,p.y,p.z]): return
            with self.lock:
                self.truth,self.truth_seen = [p.x,p.y,p.z],time.monotonic()
                if args.fleet_state:
                    self.sample_fleet_pose(msg, self.truth)
                if args.dynamic_source == "sensor":
                    q = msg.pose.pose.orientation
                    self.remember_sensor_pose(msg, self.truth, [q.x, q.y, q.z, q.w])

        def ready_reason(self, check_fleet=True):
            now = time.monotonic()
            if self.blocked_reason: return self.blocked_reason
            if self.pose is None or now-self.pose_seen>1.5: return "position unavailable or stale"
            positions = self.peer_geometry(now)
            for peer_id in peer_topics:
                if peer_id not in positions:
                    detail = f" ({peer_id})" if args.peer else ""
                    return "other robot position unavailable or stale" + detail
            if args.platform == "dog":
                if now-self.fsm_seen>1.5: return "gait telemetry stale"
                if self.init_stage!="done": return "initializing trot"
                if self.fsm!=5: return "initializing trot" if self.init_stage!="done" else "gait left trot"
                if max(self.tilt,getattr(self,"odom_tilt",0))>.25: return "tilt exceeded 0.25 rad"
                if self.count_publishers("/control_input")>1: return "another control_input publisher is active"
            else:
                if not self.px4_status_fresh(now): return "PX4 status stale"
                if args.require_ground_truth and (self.truth is None or now-self.truth_seen>1.5): return "ground truth stale"
                if args.require_ground_truth and math.dist(self.truth,self.pose[:3])>.75: return "localization disagrees with physical pose"
                if self.status.system_id != args.px4_system_id: return "PX4 system ID does not match the assigned instance"
                if self.count_publishers(f"{fmu}/in/trajectory_setpoint")>1: return "another Offboard publisher is active"
            return (self.fleet_fault(now) or self.dynamic_fault(now)) if check_fleet else ""

        def busy(self):
            return bool(self.task and self.task["state"] not in TERMINAL)

        def snapshot(self):
            with self.lock:
                reason = self.ready_reason()
                now = time.monotonic()
                peer_positions = self.peer_geometry(now)
                return {"platform":args.platform,"robot_id":robot_id,
                        "map_id":grid.map_id,"known_grid_id":grid.known_grid_id,"map_source":grid.map_source,"frame":"map",
                        "ground_projection_id":grid.ground_projection_id,"static_map_only":self.dynamic is None,
                        "map_metadata":map_metadata,
                        "map_name":(map_metadata or {}).get("version"),
                        "ready":not bool(reason),"ready_reason":reason,
                        "pose":copy.deepcopy(self.pose),"fsm":self.fsm,"tilt_rad":self.tilt,
                        "other_pose":copy.deepcopy(peer_positions.get(next(iter(peer_topics), None))),
                        "peer_poses":copy.deepcopy(peer_positions),"peer_ids":list(peer_topics),"shared_world":args.shared_world,
                        "fleet_links":{peer_id: peer.snapshot(now) for peer_id, peer in self.fleet_peers.items()},
                        "coordination_mode":"concurrent" if self.reservations else "serial",
                        "dynamic_obstacles":self.dynamic.snapshot(now) if self.dynamic else None,
                        "nav_state":self.status.nav_state if self.status else None,
                        "arming_state":self.status.arming_state if self.status else None,
                        "px4_system_id":self.status.system_id if self.status else None,
                        "px4_namespace":px4_namespace,"truth_pose":copy.deepcopy(self.truth),
                        "task":copy.deepcopy(self.task),"history":list(self.history),
                        "target_height":self.task['target'][2] if self.task else (.5 if args.platform=='dog' else 6.)}

        def submit(self,data):
            with self.lock:
                if self.busy() or (self.future and not self.future.done()): raise ValueError("busy; cancel the previous task first")
                reason = self.ready_reason()
                if reason: raise ValueError(reason)
                if data.get("frame","map")!="map": raise ValueError("only map frame is accepted; transform coordinates before submitting")
                if data.get("map_id")!=grid.map_id: raise ValueError("map version mismatch; reload the map")
                target = target_coordinates(data,args.platform,grid.height_limits)
                grid.check(target,"goal")
                start = list(self.pose[:3])
                peer_positions = self.peer_geometry(time.monotonic())
                takeoff = args.platform=="drone" and start[2]<.8
                if takeoff:
                    if any(math.dist(self.pose[:2], point[:2]) < self.peer_clearance(peer_id) + .3
                           for peer_id, point in peer_positions.items()):
                        raise ValueError("takeoff column too close to the other robot")
                    start[2] = 2.7
                    grid.check_takeoff(start[:2])
                grid.check(start,"start")
                self.cancel_event = threading.Event()
                self.task = {"id":uuid.uuid4().hex,"state":"planning","target":target,
                    "platform":args.platform, "robot_id":robot_id,
                    "start":start,"path":[],"map_id":grid.map_id,"reason":"",
                    "physical_start":list(self.pose[:3]),
                    "created":time.time(),"auto_execute":bool(data.get("execute",False)),
                    "takeoff":takeoff,"error_m":None,"peak_tilt_rad":0.,
                    "takeoff_xy":start[:2] if takeoff else None,
                    "static_map_only":self.dynamic is None,"height_limits_m":grid.height_limits if args.platform=='drone' else None}
                if self.dynamic:
                    self.task.update(dynamic_phase="clear", dynamic_events=[], replan_count=0)
                self.task["nav_settings"]={"dog_vx_max":args.dog_speed,"dog_yaw_max":args.dog_yaw_speed,
                    "planning_radius_m":grid.radius,"target_height_m":target[2],
                    "px4_map_origin":[args.origin_x,args.origin_y,args.origin_z],
                    "require_ground_truth":args.require_ground_truth,"shared_world":args.shared_world}
                self.task["nav_settings"]["drone_trajectory_speed_m_s"]=args.drone_speed
                self.task["nav_settings"]["vertical_speed_limit_m_s"]=.4
                self.task["max_localization_error_m"]=0.
                task_id = self.task["id"]
                self.peak_tilt = 0.
                obstacles = self.peer_obstacles()
                self.task["peer_poses"] = copy.deepcopy(peer_positions)
                self.task["obstacles"]=obstacles
                live = self.dynamic.obstacles(time.monotonic()) if self.dynamic else []
                self.future = self.pool.submit(grid.plan,start,target,self.cancel_event,25,
                                               obstacles + self.inflate_dynamic(live))
                self.future.add_done_callback(lambda f: self.planned(task_id,f))
                self.record("submitted")
                return task_id

        def planned(self,task_id,future):
            with self.lock:
                if not self.task or self.task["id"]!=task_id or self.task["state"]!="planning": return
                try:
                    self.task["path"] = future.result()
                    self.task["length_m"] = sum(math.dist(a,b) for a,b in zip(self.task["path"][:-1],self.task["path"][1:]))
                    self.task["state"] = "preview"
                    heights=[p[2] for p in self.task['path']]
                    self.task['height_range_m']=[min(heights),max(heights)]
                    self.publish_path()
                    self.record("planned")
                    if self.task["auto_execute"]: self.execute(task_id)
                except Exception as exc:
                    self.finish("rejected",str(exc))

        def execute(self,task_id):
            with self.lock:
                if not self.task or self.task["id"]!=task_id or self.task["state"]!="preview": raise ValueError("no matching preview task")
                reason = self.ready_reason()
                if reason: self.reject_execute(reason)
                expected = list(self.pose[:3])
                if self.task["takeoff"]: expected[2]=2.7
                if math.dist(expected,self.task["start"])>.25:
                    self.reject_execute("robot moved after preview; select and plan again", invalidate=True)
                if self.reservations and args.platform == "drone":
                    live = self.dynamic.obstacles(time.monotonic()) if self.dynamic else []
                    # Current peer bodies and occupied routes are checked by
                    # admission. Active traffic may clear while this task waits.
                    if not self.can_resume_route([list(self.pose[:3])] + self.task["path"], live, check_peers=False):
                        self.reject_execute("preview route no longer clear; plan again")
                else:
                    peer_positions = self.peer_geometry(time.monotonic())
                    for peer_id, previous in self.task["peer_poses"].items():
                        if peer_id not in peer_positions or math.dist(peer_positions[peer_id], previous)>.25:
                            self.reject_execute("other robot moved after preview; plan again")
                if self.reservations:
                    actual = list(self.truth if args.platform == "drone" else self.pose[:3])
                    route = [actual] + copy.deepcopy(self.task["path"])
                    try:
                        self.reservations.register(task_id, route, self.task["takeoff"])
                    except (ValueError, OSError) as exc:
                        self.reject_execute(str(exc))
                    self.reservation_registered = True
                    self.reserved_route = route
                    self.submitted_for_admission = time.monotonic()
                    self.next_admission = 0.
                    self.task["state"] = "queued"
                    self.task["execute_attempt"] = {"state": "accepted", "at": time.time()}
                    self.task["coordination"] = {"phase": "queued", "blockers": [], "events": []}
                    self.coordination_event("queued")
                    return
                try: fcntl.flock(self.mission_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                except BlockingIOError: self.reject_execute("other platform is navigating; wait for it to stop")
                self.start_motion(task_id)

        def reject_execute(self, reason, *, invalidate=False):
            # Callers hold the navigation lock. Keep the rejection in the task
            # and response so synchronous ROS logging cannot delay fleet state.
            self.task["execute_attempt"] = {"state": "rejected", "reason": reason, "at": time.time()}
            if invalidate:
                self.finish("rejected", reason)
            raise ValueError(reason)

        def start_motion(self, task_id):
            self.owns_mission = True
            self.control_stop_verified = False
            self.coordination_hold_since = self.coordination_clear_at = None
            self.next_coordination_check = 0.
            now = time.monotonic()
            self.task["state"] = "executing"
            self.task["started"] = time.time()
            self.reset_dynamic_wait()
            self.trace_file = open(self.logdir/(task_id+".jsonl"),"a",encoding="utf-8")
            if args.platform == "dog":
                self.motion = DogMotion(self.task["path"], self.task["target"], self.get_clock().now().nanoseconds/1e9,
                                        args.dog_speed, args.dog_yaw_speed)
            else:
                self.flight_reservation = FlightReservation(self.reserved_route) if self.reservations else None
                self.next_prefix_check = 0.
                self.flight_path = copy.deepcopy(self.task["path"])
                self.flight_path[-1] = self.task["target"]
                self.waypoint_index = 0
                self.offboard_setup_started = now
                self.ever_offboard = False
                self.reached_at = None
                self.stream_target = list(self.pose[:3])
                self.trajectory = FlightTrajectory(self.stream_target, args.drone_speed)
                self.setpoint_sim_time = self.get_clock().now().nanoseconds/1e9
                self.flight_watchdog = FlightWatchdog(self.setpoint_sim_time, self.pose[:3])
                self.stream_enabled = True
                self.stream_count = 0
                self.stream_max_gap = self.last_stream_sent = 0.
            self.record("executing")
            if args.auto_follow:
                threading.Thread(target=self.follow_for_task, args=(task_id,), daemon=True).start()

        def coordination_event(self, name, stamp=None):
            entry = self.task["coordination"]
            entry["events"].append({"event": name, "monotonic": time.monotonic() if stamp is None else stamp,
                                    "blockers": list(entry["blockers"])})
            self.record("coordination_" + name)

        def admit_motion(self, now):
            if now < self.next_admission:
                return
            self.next_admission = now + .25
            if now - self.submitted_for_admission >= QUEUE_LIMIT_S:
                self.finish("failed", "fleet route admission timed out")
                return
            if self.ready_reason():
                return
            actual = self.truth if args.platform == "drone" else self.pose[:3]
            if math.dist(actual, self.reserved_route[0]) > .25:
                self.finish("rejected", "robot moved while waiting for fleet admission")
                return
            if args.platform == "drone" and self.dynamic:
                current = [list(self.pose[:3])] + self.task["path"]
                if route_conflicts(current, self.dynamic.obstacles(now), grid.radius):
                    self.finish("rejected", "queued route no longer clear; plan again")
                    return
            task_id = self.task["id"]
            try:
                admitted, blockers = self.reservations.admit(task_id, self.peer_geometry(now))
            except ReservationBusy:
                return
            entry = self.task["coordination"]
            if blockers != entry["blockers"]:
                entry["blockers"] = blockers
                self.coordination_event("yielding" if blockers else "blockers_cleared")
            if admitted:
                entry["phase"] = "admitted"
                self.coordination_event("admitted")
                self.start_motion(task_id)

        def focus_camera(self):
            model="go2" if args.platform=="dog" else args.model_name
            with self.lock:
                source=self.truth if args.platform=="drone" and self.truth else self.pose
                point=list(source[:3]) if source else None
            requests=[("/gui/follow","gz.msgs.StringMsg",f'data: "{model}"')]
            if point:
                # Changing follow offset alone preserves the previous view
                # direction. Set a matching look-at pose as well, so switching
                # vehicles cannot leave the new target outside the frame.
                yaw=math.pi/4;pitch=math.atan2(4,math.sqrt(18))
                sy,cy=math.sin(yaw/2),math.cos(yaw/2)
                sp,cp=math.sin(pitch/2),math.cos(pitch/2)
                x,y,z=point
                pose=f'pose {{ position {{ x: {x-3} y: {y-3} z: {z+4} }} orientation {{ x: {-sy*sp} y: {cy*sp} z: {sy*cp} w: {cy*cp} }} }}'
                requests.extend([("/gui/follow/offset","gz.msgs.Vector3d","x: -3 y: -3 z: 4"),
                                 ("/gui/move_to/pose","gz.msgs.GUICamera",pose)])
            else:
                requests.insert(0,("/gui/move_to","gz.msgs.StringMsg",f'data: "{model}"'))
            for service,request_type,request in requests:
                try:
                    result=subprocess.run(["gz","service","-s",service,"--reqtype",request_type,
                        "--reptype","gz.msgs.Boolean","--timeout","1500","--req",request],
                        check=True,capture_output=True,text=True,timeout=4)
                except (OSError,subprocess.SubprocessError) as exc:
                    raise ValueError("Gazebo camera request failed; open its GUI first") from exc
                if "true" not in result.stdout.lower():
                    raise ValueError("Gazebo camera is unavailable; open its GUI first")
            return {"ok":True,"model":model}

        def follow_for_task(self,task_id):
            try:self.focus_camera()
            except Exception as exc:
                self.get_logger().warning(f"Camera follow unavailable: {exc}")
                with self.lock:
                    if self.task and self.task["id"]==task_id:self.task["camera_warning"]=str(exc)

        def cancel(self,task_id=None):
            with self.lock:
                if not self.busy(): return False
                if task_id and task_id!=self.task["id"]: raise ValueError("task ID mismatch")
                self.cancel_event.set()
                if self.task["state"] in ("planning","preview","queued"):
                    self.finish("cancelled","cancelled before motion")
                elif self.task["state"] not in ("stopping","cancelling"):
                    self.begin_stop("cancelled","cancel requested")
                return True

        def begin_stop(self,state,reason,*,cause=None):
            self.stopped_state = state
            self.task["stop_trigger_reason"] = reason
            if cause:
                self.task["stop_cause"] = cause
                self.task["stop_confirmed"] = False
            self.task["reason"] = reason
            self.task["state"] = "cancelling" if state=="cancelled" else "stopping"
            # Motion settling follows physics time; telemetry watchdogs and
            # the bounded stop deadline must continue to use steady time.
            self.stop_requested_at = time.monotonic()
            drone_deadline = 7. if self.dynamic else 3.
            self.stop_until = self.stop_requested_at + (drone_deadline if args.platform=="drone" else 15.)
            self.stop_sim_started = self.get_clock().now().nanoseconds/1e9
            self.stop_pose = list(self.pose[:3]) if self.pose else None
            self.stop_samples.clear()
            self.stop_stable_since = None
            if args.platform=="dog":
                # Let trot bring swing feet down under the existing hard-tilt failsafe.
                self.send_dog()
            else:
                self.stream_target = list(self.pose[:3]) if self.pose else self.stream_target
                self.hold()
            self.record("stopping")
            self.reset_dynamic_wait()

        def finish(self,state,reason=""):
            self.task["state"],self.task["reason"] = state,reason
            self.task["finished"] = time.time()
            self.task["final_pose"] = list(self.pose) if self.pose else None
            self.task["peak_tilt_rad"] = self.peak_tilt
            if args.platform=="drone":
                self.task["heartbeat_count"]=self.stream_count
                self.task["heartbeat_max_wall_gap_s"]=self.stream_max_gap
            if self.pose:
                self.task["error_m"] = math.dist(self.pose[:2 if args.platform=="dog" else 3],
                                                self.task["target"][:2 if args.platform=="dog" else 3])
            if self.reservation_registered:
                confirmed = self.control_stop_verified or not self.owns_mission
                stop_time = time.monotonic()
                try:
                    self.reservations.finish(self.task["id"], confirmed)
                except (ValueError, OSError) as exc:
                    # Keep the ledger row if release could not be written.
                    # Other robots must still treat the corridor as occupied.
                    confirmed = False
                    self.blocked_reason = "fleet reservation could not be released; restart the simulation"
                    self.task["coordination"]["release_error"] = str(exc)
                self.reservation_registered = False
                entry = self.task["coordination"]
                entry["phase"] = "released" if confirmed else "blocked"
                self.coordination_event(entry["phase"], stamp=stop_time)
            self.record("finished")
            (self.logdir/(self.task["id"]+".json")).write_text(json.dumps(self.task,indent=2),encoding="utf-8")
            self.history.append({k:self.task.get(k) for k in ["id","state","target","error_m","reason"]})
            self.results[self.task["id"]] = copy.deepcopy(self.task)
            while len(self.results)>30: self.results.popitem(last=False)
            if self.trace_file: self.trace_file.close(); self.trace_file=None
            self.motion = None
            if self.owns_mission:
                if not self.reservations:
                    fcntl.flock(self.mission_lock,fcntl.LOCK_UN)
                self.owns_mission=False

        def record(self,event,command=None):
            if self.trace_file:
                entry = {"event":event,"wall_time":time.time(),
                    "monotonic":time.monotonic(),"sim_ns":self.get_clock().now().nanoseconds,
                    "task_id":self.task["id"],"state":self.task["state"],"pose":self.pose,
                    "truth":self.truth,"tilt":self.tilt,"odom_tilt":getattr(self,"odom_tilt",None),"command":command,
                    "reason":self.task.get("reason","")}
                if args.platform == "dog":
                    entry.update(dog_phase=self.motion.phase if self.motion else None, fsm=self.fsm,
                                 dog_speed=self.dog_speed if math.isfinite(self.dog_speed) else None,
                                 yaw_rate=self.yaw_rate, wave=self.dog_wave, foot_loads_n=self.dog_foot_loads)
                self.trace_file.write(json.dumps(entry)+"\n")
                if event != "sample":
                    self.trace_file.flush()

        def send_dog(self,vx=0.,yaw=0.,command=0):
            msg = Inputs()
            msg.ly,msg.rx,msg.command = float(vx/.30),float(yaw/.10),command
            self.dog_pub.publish(msg)

        def initialize_dog(self,now):
            if self.blocked_reason:return
            if self.init_stage=="done": return
            if self.pose is None or now-self.fsm_seen>1.5: return
            if self.count_publishers("/control_input")>1:
                self.blocked_reason="another control_input publisher is active"; return
            if now-self.init_started>90:
                self.blocked_reason="trot initialization timeout; restart after checking simulator"; return
            if self.fsm==5:
                self.init_stage="done"; return
            if now<self.init_until:
                self.send_dog(command=self.init_command if self.init_stage=="pulse" else 0)
                return
            if self.init_stage=="pulse":
                self.init_stage,self.init_command,self.init_until="wait",0,now+3.
                return
            self.init_stage,self.init_command,self.init_until="pulse",4 if self.fsm==3 else 2,now+.3

        def stamp(self):
            # PX4 v1.17 ucdr_deserialize treats a zero timestamp as
            # hrt_absolute_time() at receipt (Tools/msg/templates/ucdr/msg.h.em).
            # Echoing outbound timestamps reuses the previous XRCE offset;
            # a time-sync adjustment can then age a fresh heartbeat by seconds.
            # Receipt stamping preserves PX4's normal arrival-rate failsafe.
            return 0

        def px4_command(self,cmd,p1=0.,p2=0.,p3=0.):
            msg=self.PX4Command()
            msg.timestamp=self.stamp();msg.command=cmd
            msg.param1,msg.param2,msg.param3=float(p1),float(p2),float(p3)
            msg.target_system=args.px4_system_id
            msg.target_component=msg.source_system=msg.source_component=1
            msg.from_external=True
            self.command_pub.publish(msg);self.last_command=time.monotonic()

        def hold(self):
            if self.status and self.status.arming_state==self.PX4Status.ARMING_STATE_ARMED:
                self.px4_command(self.PX4Command.VEHICLE_CMD_DO_SET_MODE,1,4,3)

        def stream(self):
            while not self.heartbeat_stop.wait(.05):
                with self.lock:
                    if not self.stream_enabled or self.stream_target is None: continue
                    target=list(self.stream_target);stamp=self.stamp()
                mode=self.OffboardMode();mode.timestamp=stamp;mode.position=True
                sp=self.Setpoint();sp.timestamp=stamp
                sp.position=[target[1]-args.origin_y,target[0]-args.origin_x,args.origin_z-target[2]]
                sp.velocity=sp.acceleration=sp.jerk=[math.nan]*3
                sp.yaw=sp.yawspeed=math.nan
                try:
                    self.offboard_pub.publish(mode);self.setpoint_pub.publish(sp)
                    sent=time.monotonic()
                    if self.last_stream_sent:self.stream_max_gap=max(self.stream_max_gap,sent-self.last_stream_sent)
                    self.last_stream_sent=sent;self.stream_count+=1
                except Exception:
                    if not self.heartbeat_stop.is_set(): self.get_logger().error("Offboard stream publication failed")

        def inflate_dynamic(self, obstacles):
            return [(center, radius + grid.radius) for center, radius in obstacles]

        def reset_dynamic_wait(self):
            if self.replan_cancel:
                self.replan_cancel.set()
            self.replan_future = self.replan_cancel = None
            self.wait_started = self.clear_started = None
            self.next_replan = 0.

        def dynamic_event(self, event, now):
            self.task["dynamic_events"].append(
                {"event": event, "monotonic": now, "pose": list(self.pose[:3])}
            )
            self.record(event)

        def remaining_route(self, point):
            if args.platform == "dog":
                return [point] + [[*xy, .5] for xy in self.motion.points[self.motion.index:]]
            return [point] + self.flight_path[self.waypoint_index:]

        def can_resume_route(self, route, obstacles, *, check_peers=True):
            if (route_conflicts(route, obstacles, grid.radius)
                    or (check_peers and route_conflicts(route, self.peer_obstacles(), 0.))):
                return False
            try:
                if args.platform == "drone" and route[0][2] < 1.2 and self.task["takeoff"]:
                    if math.dist(route[0][:2], self.task["takeoff_xy"]) > .25:
                        return False
                    grid.check_takeoff(self.task["takeoff_xy"])
                    grid.check_segments(route[1:])
                else:
                    grid.check_segments(route)
            except ValueError:
                return False
            return True

        def resume_dynamic_route(self, route, now, replanned):
            self.reset_dynamic_wait()
            if replanned:
                self.task["path"] = route
                self.task["length_m"] = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
                self.task["height_range_m"] = [min(p[2] for p in route), max(p[2] for p in route)]
                self.task["replan_count"] += 1
                self.publish_path()
            self.reset_control_route(route, now, reservation_replaced=replanned)
            self.task["dynamic_phase"] = "clear"
            self.dynamic_event("dynamic_replanned" if replanned else "dynamic_resumed", now)

        def reset_control_route(self, route, now, *, reservation_replaced=False):
            sim = self.get_clock().now().nanoseconds / 1e9
            if args.platform == "dog":
                self.motion = DogMotion(route, self.task["target"], sim, args.dog_speed, args.dog_yaw_speed)
            else:
                self.flight_reservation = (FlightReservation(self.reserved_route, segment_offset=1)
                                           if self.reservations and reservation_replaced else None)
                self.flight_path = route[1:]
                self.waypoint_index = 0
                self.stream_target = list(route[0])
                self.trajectory = FlightTrajectory(self.stream_target, args.drone_speed)
                self.setpoint_sim_time = sim
                self.flight_watchdog.reset_progress(sim, route[0])
                self.reached_at = None
                if not self.ever_offboard:
                    self.offboard_setup_started = now

        def reserve_updated_route(self, route):
            if not self.reservations:
                return True
            actual = self.truth if args.platform == "drone" else self.pose[:3]
            protected = [list(actual)] + route
            try:
                updated = self.reservations.replace(self.task["id"], protected)
            except ReservationBusy:
                return False
            if not updated:
                return False
            self.reserved_route = protected
            self.coordination_event("route_updated")
            return True

        def dynamic_tick(self, point, now):
            """Return true while the normal controller may advance."""
            if self.dynamic is None:
                return True
            live = self.dynamic.obstacles(now)
            route = self.remaining_route(point)
            lookahead = 1.8 if args.platform == "dog" else 2.4
            conflict = route_conflicts(corridor(route, lookahead), live, grid.radius)
            if self.wait_started is None:
                if not conflict:
                    return True
                self.wait_started = now
                self.task["dynamic_phase"] = "waiting"
                if args.platform == "drone":
                    self.stream_target = list(point)
                self.dynamic_event("dynamic_wait", now)
            if args.platform == "dog":
                self.send_dog()
            elif self.ever_offboard and self.status.nav_state != self.PX4Status.NAVIGATION_STATE_OFFBOARD:
                self.begin_stop("failed", "PX4 exited Offboard during obstacle pause", cause="dynamic_blocked")
                return False
            if now - self.wait_started >= MAX_WAIT_S:
                self.begin_stop("failed", "dynamic obstacle prevents a safe route", cause="dynamic_blocked")
                return False
            if not conflict and self.can_resume_route(route, live):
                if self.clear_started is None:
                    self.clear_started = now
                if now - self.clear_started >= RESUME_CLEAR_S:
                    self.resume_dynamic_route(route, now, replanned=False)
                return False
            self.clear_started = None
            # Keep the takeoff column until the vehicle reaches the 3D grid's
            # normal planning altitude. A blocked column warrants waiting.
            if now - self.wait_started < REPLAN_AFTER_S or (args.platform == "drone" and point[2] < 1.35):
                return False
            if self.replan_future is not None:
                if not self.replan_future.done():
                    return False
                try:
                    path = self.replan_future.result()
                    anchored = [point] + path[1:]
                    if (math.dist(point, path[0]) <= .25 and self.can_resume_route(anchored, live)
                            and self.reserve_updated_route(anchored)):
                        self.resume_dynamic_route(anchored, now, replanned=True)
                        return False
                except ValueError:
                    pass
                self.replan_future = self.replan_cancel = None
                self.next_replan = now + 1.
                self.task["dynamic_phase"] = "waiting"
            if now >= self.next_replan:
                self.replan_cancel = threading.Event()
                self.replan_future = self.pool.submit(grid.plan, point, self.task["target"], self.replan_cancel,
                                                      REPLAN_BUDGET_S, self.peer_obstacles() + self.inflate_dynamic(live))
                self.task["dynamic_phase"] = "replanning"
                self.dynamic_event("dynamic_replan_started", now)
            return False

        def coordination_tick(self, point, now):
            if not self.reservations:
                return True
            phase = self.task["coordination"]
            if now >= self.next_coordination_check:
                self.next_coordination_check = now + .1
                actual = self.truth if args.platform == "drone" else point
                deviation = min(segment_distance(actual, a, b)
                                for a, b in zip(self.reserved_route, self.reserved_route[1:]))
                if deviation > TRACKING_LIMIT_M:
                    self.begin_stop("failed", "robot left its reserved corridor", cause="coordination_conflict")
                    return False
                route = self.remaining_route(point)
                speed = args.dog_speed if args.platform == "dog" else args.drone_speed
                intent = trajectory_preview(point, route[1:], speed, .4)
                sim_ns = self.get_clock().now().nanoseconds
                blockers = []
                for peer_id, peer in self.fleet_peers.items():
                    packet = peer.packet
                    if not peer.fresh(now) or packet["state"] not in ("executing", "stopping", "cancelling"):
                        continue
                    peer_intent = packet["trajectory"]
                    if peer_id == "dog":
                        peer_intent = [[t, x, y, .5] for t, x, y, _ in peer_intent]
                    age = (sim_ns - packet["sim_stamp_ns"]) / 1e9
                    if timed_gap(intent, peer_intent, age) < body_radius(robot_id) + body_radius(peer_id) + .22:
                        blockers.append(peer_id)
                if blockers:
                    self.coordination_clear_at = None
                    phase["blockers"] = blockers
                    if self.coordination_hold_since is None:
                        self.coordination_hold_since = now
                        phase["phase"] = "holding"
                        if args.platform == "drone":
                            self.stream_target = list(point)
                        self.coordination_event("holding")
                elif self.coordination_hold_since is not None:
                    if self.coordination_clear_at is None:
                        self.coordination_clear_at = now
                    if now - self.coordination_clear_at >= RESUME_CLEAR_S:
                        obstacles = self.dynamic.obstacles(now) if self.dynamic else []
                        if self.can_resume_route(route, obstacles) and self.reserve_updated_route(route):
                            self.reset_control_route(route, now, reservation_replaced=True)
                            self.coordination_hold_since = self.coordination_clear_at = None
                            phase["phase"] = "admitted"
                            phase["blockers"] = []
                            self.coordination_event("resumed")
                            return False
            if self.coordination_hold_since is None:
                return True
            if args.platform == "dog":
                self.send_dog()
            if now - self.coordination_hold_since >= GUARD_HOLD_LIMIT_S:
                self.begin_stop("failed", "fleet trajectory conflict did not clear", cause="coordination_conflict")
            return False

        def release_passed_flight_route(self, now):
            if self.flight_reservation is None or now < self.next_prefix_check:
                return
            self.next_prefix_check = now + .25
            # Retain the launch column until truth reaches the nominal climb-out.
            if self.task["takeoff"] and self.truth[2] < 2.5:
                return
            passed = self.flight_reservation.passed_prefix(self.truth, self.waypoint_index)
            if passed is None:
                return
            cut_m, remaining = passed
            release_time = time.monotonic()
            try:
                if not self.reservations.replace(self.task["id"], remaining):
                    return
            except ReservationBusy:
                return
            self.flight_reservation.released_m = cut_m
            self.reserved_route = remaining
            self.task["coordination"]["released_prefix_m"] = cut_m
            self.coordination_event("prefix_released", stamp=release_time)

        def drone_tick(self,now):
            S=self.PX4Status
            sim_time=self.get_clock().now().nanoseconds/1e9
            dt=sim_time-self.setpoint_sim_time;self.setpoint_sim_time=sim_time
            self.flight_watchdog.check_duration(sim_time, self.task["length_m"], args.drone_speed)
            setup_elapsed = now - self.offboard_setup_started
            if setup_elapsed < 2.: return
            if self.status.nav_state!=S.NAVIGATION_STATE_OFFBOARD:
                if self.ever_offboard: raise ValueError("PX4 unexpectedly exited Offboard")
                if setup_elapsed > 20.: raise ValueError("Offboard entry timed out")
                if now-self.last_command>1: self.px4_command(self.PX4Command.VEHICLE_CMD_DO_SET_MODE,1,6)
                return
            self.ever_offboard=True
            if self.status.arming_state!=S.ARMING_STATE_ARMED:
                if setup_elapsed > 20.: raise ValueError("arming timed out")
                if now-self.last_command>1: self.px4_command(self.PX4Command.VEHICLE_CMD_COMPONENT_ARM_DISARM,1)
                return
            target=self.flight_path[self.waypoint_index]
            self.stream_target=self.trajectory.tick(target,self.pose[:3],dt)
            self.flight_watchdog.check_progress(sim_time, self.pose[:3])
            self.release_passed_flight_route(now)
            final=self.waypoint_index==len(self.flight_path)-1
            if self.trajectory.done and math.dist(self.pose[:3],target)<(.20 if not final else .45):
                if not final:
                    self.waypoint_index+=1
                elif not args.require_ground_truth or math.dist(self.truth,self.task["target"])<.5:
                    if self.reached_at is None: self.reached_at=now
                    if now-self.reached_at>=2: self.begin_stop("succeeded","goal reached; confirming Hold")
            else: self.reached_at=None

        def tick(self):
            with self.lock:
                now=time.monotonic()
                if args.platform=="dog": self.initialize_dog(now)
                if not self.busy():
                    if args.platform=="dog" and self.init_stage=="done": self.send_dog()
                    return
                state=self.task["state"]
                if args.platform=="dog":
                    self.peak_tilt=max(self.peak_tilt,self.tilt,getattr(self,"odom_tilt",0))
                if state in ("planning","preview"): return
                if state == "queued":
                    if args.platform == "dog":
                        self.send_dog()
                    try:
                        self.admit_motion(now)
                    except (ValueError, OSError) as exc:
                        if self.owns_mission:
                            self.begin_stop("failed", str(exc), cause="coordination_conflict")
                        else:
                            self.finish("failed", str(exc))
                    return
                if state in ("stopping","cancelling"):
                    if args.platform=="dog":
                        self.send_dog()
                        sim=self.get_clock().now().nanoseconds/1e9
                        if self.pose:self.stop_samples.append((sim,list(self.pose[:2])))
                        recent=[p for t,p in self.stop_samples if sim-t<.5]
                        moving=len(recent)<2 or math.dist(recent[0],recent[-1])>.04
                        stale=self.pose is None or now-self.pose_seen>1.5 or now-self.fsm_seen>1.5
                        drift=self.pose is not None and self.stop_pose is not None and math.dist(self.pose[:2],self.stop_pose[:2])>.30
                        if moving or stale or drift or not self.dog_feedback().settled:
                            self.stop_stable_since = None
                        elif self.stop_stable_since is None:
                            self.stop_stable_since = sim
                        settled = (self.stop_stable_since is not None and sim-self.stop_stable_since>=.4
                                   and sim-self.stop_sim_started>=2.)
                        if settled:
                            self.control_stop_verified = True
                            if self.task.get("stop_cause"):
                                self.task["stop_confirmed"] = True
                            elif self.stopped_state=="failed":
                                self.blocked_reason="navigation fault; inspect robot before restarting"
                            self.finish(self.stopped_state,self.task["reason"])
                        elif drift or now>=self.stop_until or (stale and self.dynamic is None):
                            self.blocked_reason="stop not confirmed; check robot before restarting navigation"
                            self.finish("failed",self.blocked_reason)
                    else:
                        if now-self.last_command>.4: self.hold()
                        confirmed=self.px4_status_fresh(now) and (self.dynamic is None or self.status_seen >= self.stop_requested_at) and (
                            self.status.nav_state==self.PX4Status.NAVIGATION_STATE_AUTO_LOITER or
                            self.status.arming_state!=self.PX4Status.ARMING_STATE_ARMED)
                        if confirmed:
                            self.control_stop_verified = True
                            self.stream_enabled=False
                            if self.task.get("stop_cause"):
                                self.task["stop_confirmed"] = True
                            end=self.stopped_state
                            if end=="succeeded" and (now-self.pose_seen>1.5 or math.dist(self.pose[:3],self.task["target"])>=.5):
                                end="failed";self.task["reason"]="Hold confirmed but final goal error exceeded tolerance"
                            self.finish(end,self.task["reason"])
                        elif now>=self.stop_until:
                            self.blocked_reason="Hold not confirmed; inspect PX4 failsafe before restarting"
                            self.stream_enabled=False
                            self.finish("failed",self.blocked_reason)
                    return
                try:
                    if args.platform=="dog":
                        self.peak_tilt=max(self.peak_tilt,self.tilt,getattr(self,"odom_tilt",0))
                    elif args.require_ground_truth and self.pose and self.truth:
                        self.task["max_localization_error_m"]=max(self.task["max_localization_error_m"],math.dist(self.pose[:3],self.truth))
                    reason=self.ready_reason(check_fleet=False)
                    if reason: raise ValueError(reason)
                    reason = self.fleet_fault(now)
                    if reason:
                        self.task["fleet_fault_detail"] = {
                            peer_id: peer.snapshot(now) for peer_id, peer in self.fleet_peers.items() if not peer.fresh(now)
                        }
                        self.begin_stop("failed", reason, cause="fleet_state_expired")
                        return
                    point=list(self.pose[:3])
                    if any(math.dist(point, pose) < self.peer_clearance(peer_id)
                           for peer_id, pose in self.peer_geometry(now).items()):
                        raise ValueError("other robot physical clearance is insufficient")
                    low_takeoff=(args.platform=='drone' and self.task['takeoff'] and point[2]<1.2
                                 and math.dist(point[:2],self.task['takeoff_xy'])<=.25)
                    if not low_takeoff and (args.platform=="dog" or point[2]>=.8):
                        if not grid.safe(point,physical=True): raise ValueError("left observed-free physical clearance")
                    truth_low_takeoff=(args.require_ground_truth and self.task['takeoff'] and self.truth[2]<1.2
                                       and math.dist(self.truth[:2],self.task['takeoff_xy'])<=.25)
                    if args.require_ground_truth and not truth_low_takeoff and self.truth[2]>=.8 and not grid.safe(self.truth,physical=True):
                        raise ValueError("physical truth left observed-free clearance")
                    if self.dynamic_fault(now):
                        self.begin_stop("failed", self.dynamic_fault(now), cause="perception_stale")
                        return
                    if not self.coordination_tick(point, now):
                        return
                    if not self.dynamic_tick(point, now):
                        return
                    if args.platform=="dog":
                        self.peak_tilt=max(self.peak_tilt,self.tilt,getattr(self,"odom_tilt",0))
                        if self.motion.deviation(self.pose[:2])>.30: raise ValueError("tracking deviation exceeded 0.30 m")
                        vx,yaw,done=self.motion.tick([self.pose[0],self.pose[1],self.pose[3]],
                                                   self.get_clock().now().nanoseconds/1e9, self.dog_feedback())
                        self.send_dog(vx,yaw)
                        if now-self.last_trace>.2: self.record("sample",[vx,yaw]);self.last_trace=now
                        if done:
                            self.control_stop_verified = True
                            self.finish("succeeded","settled goal reached")
                    else:
                        self.drone_tick(now)
                        if now-self.last_trace>.2: self.record("sample",self.stream_target);self.last_trace=now
                except Exception as exc:
                    self.begin_stop("failed",str(exc))

        def publish_path(self):
            msg=RosPath();msg.header.frame_id="map";msg.header.stamp=self.get_clock().now().to_msg()
            for point in self.task["path"]:
                pose=PoseStamped();pose.header=msg.header
                pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=point
                pose.pose.orientation.w=1.;msg.poses.append(pose)
            self.pub_path.publish(msg)

        def publish_status(self):
            if self.pub_status.get_subscription_count():
                self.pub_status.publish(String(data=json.dumps(self.snapshot(), allow_nan=False)))
            if self.pose:
                p=PoseStamped();p.header.frame_id="map";p.header.stamp=self.get_clock().now().to_msg()
                p.pose.position.x,p.pose.position.y,p.pose.position.z=self.pose[:3]
                p.pose.orientation.z=math.sin(self.pose[3]/2);p.pose.orientation.w=math.cos(self.pose[3]/2)
                self.pub_pose.publish(p)

        def clicked(self,msg):
            try: self.submit({"x":msg.point.x,"y":msg.point.y,"frame":msg.header.frame_id,"map_id":grid.map_id})
            except Exception as exc: self.get_logger().warning(f"Click rejected: {exc}")

        def goal_pose(self,msg):
            try:self.submit({'x':msg.pose.position.x,'y':msg.pose.position.y,'z':msg.pose.position.z,
                             'frame':msg.header.frame_id,'map_id':grid.map_id})
            except Exception as exc:self.get_logger().warning(f'Pose goal rejected: {exc}')

        def execute_service(self,request,response):
            try:
                self.execute(self.task["id"] if self.task else None);response.success=True;response.message="executing"
            except Exception as exc: response.message=str(exc)
            return response

        def cancel_service(self,request,response):
            response.success=self.cancel();response.message="cancel requested" if response.success else "no active task"
            return response

        def action_goal(self,goal):
            return GoalResponse.ACCEPT if not self.busy() and not self.ready_reason() and goal.pose.header.frame_id=="map" else GoalResponse.REJECT

        def action_cancel(self,handle):
            task_id=self.action_ids.get(bytes(handle.goal_id.uuid))
            if task_id: self.cancel(task_id)
            return CancelResponse.ACCEPT

        def action_execute(self,handle):
            key=bytes(handle.goal_id.uuid)
            result=NavigateToPose.Result()
            try:
                p=handle.request.pose.pose.position
                task_id=self.submit({"x":p.x,"y":p.y,"z":p.z,"frame":"map","map_id":grid.map_id,"execute":True})
                self.action_ids[key]=task_id
                while rclpy.ok():
                    if handle.is_cancel_requested: self.cancel(task_id)
                    snap=self.snapshot();task=snap["task"]
                    if task["id"]!=task_id:
                        with self.lock: task=copy.deepcopy(self.results.get(task_id))
                        if task is None: raise ValueError("task result unavailable")
                    if task["state"] in TERMINAL: break
                    feedback=NavigateToPose.Feedback()
                    feedback.current_pose.header.frame_id="map"
                    if snap["pose"]:
                        feedback.current_pose.pose.position.x,feedback.current_pose.pose.position.y,feedback.current_pose.pose.position.z=snap["pose"][:3]
                        feedback.current_pose.pose.orientation.w=1.
                        dims=2 if args.platform=='dog' else 3
                        feedback.distance_remaining=float(math.dist(snap["pose"][:dims],task["target"][:dims]))
                    handle.publish_feedback(feedback);time.sleep(.1)
                if task["state"]=="succeeded": handle.succeed()
                elif task["state"]=="cancelled" and handle.is_cancel_requested: handle.canceled()
                else:
                    if hasattr(result,"error_code"): result.error_code=1
                    if hasattr(result,"error_msg"): result.error_msg=task["reason"]
                    handle.abort()
            except Exception as exc:
                if hasattr(result,"error_code"): result.error_code=1
                if hasattr(result,"error_msg"): result.error_msg=str(exc)
                handle.abort()
            finally: self.action_ids.pop(key,None)
            return result

    node=Navigation()
    map_cache={}
    occupied=np.argwhere(grid.states==2)
    stride=max(1,math.ceil(len(occupied)/25000))
    scene_bytes=json.dumps({'cell':grid.cell,'origin':grid.origin.tolist(),'shape':grid.shape,'map_id':grid.map_id,'known_grid_id':grid.known_grid_id,'map_source':grid.map_source,
                           'display_stride':stride,'occupied_voxels':occupied[::stride].tolist()}).encode()
    html=(Path(__file__).resolve().parent/"click_navigation.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*unused): pass
        def reply(self,code,payload,mime="application/json"):
            body=payload if isinstance(payload,bytes) else json.dumps(payload,allow_nan=False).encode()
            self.send_response(code);self.send_header("Content-Type",mime+"; charset=utf-8")
            self.send_header("Content-Length",str(len(body)));self.send_header("Cache-Control","no-store")
            self.send_header("X-Content-Type-Options","nosniff");self.end_headers()
            try: self.wfile.write(body)
            except (BrokenPipeError,ConnectionResetError): pass

        def do_GET(self):
            path=urlsplit(self.path)
            if path.path=="/": self.reply(200,html,"text/html")
            elif path.path=="/api/map":
                try:
                    z=float(parse_qs(path.query).get('z',[.5 if args.platform=='dog' else 6.])[0])
                    if not math.isfinite(z) or not 0<=z<10.8:raise ValueError('height outside map')
                    key=grid.index([0,0,z])[2]
                    with node.lock:
                        if key not in map_cache:map_cache[key]=json.dumps(grid.view(z)).encode()
                    self.reply(200,map_cache[key])
                except ValueError as exc:self.reply(400,{'error':str(exc)})
            elif path.path=="/api/scene": self.reply(200,scene_bytes)
            elif path.path=="/api/status": self.reply(200,node.snapshot())
            elif path.path=="/api/diagnostics": self.reply(200,node.timing.snapshot())
            else: self.reply(404,{"error":"not found"})

        def do_POST(self):
            # Same-origin local UI only. Reject browser cross-origin writes.
            if self.headers.get("Origin") and self.headers["Origin"] not in (f"http://127.0.0.1:{args.port}",f"http://localhost:{args.port}"):
                return self.reply(403,{"error":"origin rejected"})
            try:
                if self.headers.get_content_type()!="application/json": raise ValueError("JSON content type required")
                size=int(self.headers.get("Content-Length","0"))
                if not 0<size<=4096: raise ValueError("invalid request length")
                data=json.loads(self.rfile.read(size))
                if not isinstance(data,dict): raise ValueError("JSON object required")
                if self.path=="/api/goal": result={"task_id":node.submit(data)}
                elif self.path=="/api/execute": node.execute(data.get("task_id"));result={"ok":True}
                elif self.path=="/api/cancel": result={"ok":node.cancel(data.get("task_id"))}
                elif self.path=="/api/camera": result=node.focus_camera()
                else: return self.reply(404,{"error":"not found"})
                self.reply(200,result)
            except (ValueError,KeyError,TypeError) as exc: self.reply(409,{"error":str(exc)})

    server=ThreadingHTTPServer(("127.0.0.1",args.port),Handler)
    server.daemon_threads=True
    threading.Thread(target=server.serve_forever,daemon=True).start()
    executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    print(f"CLICK_NAV_READY http://localhost:{args.port} platform={args.platform} map={grid.map_id}",flush=True)
    try:
        if args.fleet_state:
            # Yield between dispatches when several DDS sources are ready.
            # Four busy executors otherwise compete with the simulator and
            # can delay even small control and telemetry callbacks.
            while rclpy.ok():
                executor.spin_once(timeout_sec=.04)
                time.sleep(.001)
        else:
            executor.spin()
    except KeyboardInterrupt: pass
    finally:
        node.cancel()
        until=time.monotonic()+(16 if args.platform=="dog" else 4)
        while node.busy() and rclpy.ok() and time.monotonic()<until:
            executor.spin_once(timeout_sec=.05)
        if args.dynamic_source == "sensor":
            node.sensor_inbox.close()
            node.sensor_thread.join()
        node.heartbeat_stop.set()
        node.fleet_stop.set()
        if args.fleet_state: node.fleet_thread.join(timeout=1)
        if args.platform=="drone": node.heartbeat.join(timeout=1)
        else: node.send_dog()
        node.cancel_event.set();node.pool.shutdown(wait=True,cancel_futures=True)
        server.shutdown();server.server_close()
        executor.shutdown();node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=="__main__": main()
