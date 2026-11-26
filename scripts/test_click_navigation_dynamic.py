#!/usr/bin/env python3
"""Run bounded observation and motion tests against an isolated fleet SITL run."""

import argparse
from contextlib import suppress
import json
import math
from pathlib import Path
import subprocess
import time
from urllib.error import HTTPError, URLError

from test_click_navigation_fleet import TERMINAL, request, require, wait_ready


MODEL = "stage3_test_obstacle"
SERVICE_PREFIX = "/world/chemical_plant_v4/"
PARKED = [-13., -12., .45]


def wait_for(read, predicate, timeout, description):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = read()
        if predicate(last):
            return last
        time.sleep(.25)
    if isinstance(last, dict) and "robot_id" in last:
        task = last["task"]
        last = {"pose": last["pose"], "dynamic": last["dynamic_obstacles"],
                "ready_reason": last["ready_reason"], "task_state": task["state"] if task else None}
    raise RuntimeError(f"{description} timed out; last sample: {str(last)[:600]}")


OBSTACLE_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="stage3_test_obstacle">
    <link name="body">
      <gravity>false</gravity>
      <inertial><mass>8</mass><inertia>
        <ixx>0.415</ixx><iyy>0.415</iyy><izz>0.415</izz>
      </inertia></inertial>
      <collision name="collision"><geometry><sphere><radius>0.36</radius></sphere></geometry></collision>
      <visual name="visual"><geometry><sphere><radius>0.36</radius></sphere></geometry>
        <material><ambient>0.9 0.2 0.04 1</ambient><diffuse>0.9 0.2 0.04 1</diffuse></material>
      </visual>
    </link>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions><odom_frame>map</odom_frame><robot_base_frame>stage3_test_obstacle/body</robot_base_frame>
      <odom_topic>/stage3/obstacle/odometry</odom_topic><odom_publish_frequency>20</odom_publish_frequency>
    </plugin>
  </model>
</sdf>
"""


def pose_message(point):
    return f"position: {{x: {point[0]}, y: {point[1]}, z: {point[2]}}}, orientation: {{w: 1}}"


def invoke_service(service, request_type, payload, timeout=3):
    completed = subprocess.run(
        ["gz", "service", "-s", SERVICE_PREFIX + service, "--reqtype", "gz.msgs." + request_type,
         "--reptype", "gz.msgs.Boolean", "--timeout", str(round(timeout * 1000)), "--req", payload],
        capture_output=True, text=True, timeout=timeout + 3, check=True,
    )
    require("data: true" in completed.stdout, f"Gazebo {service} failed: {completed.stdout} {completed.stderr}")


class Obstacle:
    def __init__(self, run_dir):
        self.sdf = (run_dir / "stage3_test_obstacle.sdf").resolve()
        self.created = False

    def spawn(self):
        wait_for(lambda: subprocess.check_output(["gz", "service", "-l"], text=True, timeout=6),
                 lambda services: SERVICE_PREFIX + "create" in services, 85, "Gazebo create service")
        self.sdf.write_text(OBSTACLE_SDF, encoding="utf-8")
        invoke_service("create", "EntityFactory",
                       f'sdf_filename: "{self.sdf}", name: "{MODEL}", allow_renaming: false, pose: {{{pose_message(PARKED)}}}')
        self.created = True

    def move(self, point):
        invoke_service("set_pose", "Pose", f'name: "{MODEL}", {pose_message(point)}')

    def remove(self):
        if self.created:
            invoke_service("remove", "Entity", f'name: "{MODEL}", type: MODEL')
            self.created = False


def located(state, robot):
    return state["pose"][:3] if robot == "dog" else state["truth_pose"]


def request_when_ready(base, robot, action, data):
    deadline = time.monotonic() + 20
    while True:
        try:
            return request(base, robot, action, data)
        except HTTPError as exc:
            detail = json.load(exc)["error"]
            if exc.code != 409 or not any(word in detail for word in ("stale", "missing", "initializing")) or time.monotonic() >= deadline:
                raise RuntimeError(f"{robot} {action}: {detail}") from exc
            time.sleep(.2)


def submit(base, robot, point):
    state = wait_for(lambda: request(base, robot), lambda status: status["ready"], 25, f"{robot} ready to plan")
    target = dict(zip(("x", "y", "z"), point), map_id=state["map_id"], frame="map", execute=False)
    task_id = request_when_ready(base, robot, "goal", target)["task_id"]
    task = wait_for(lambda: request(base, robot)["task"], lambda task: task["state"] != "planning",
                    35, f"{robot} preview")
    require(task["state"] == "preview", f"{robot}: preview rejected ({task['reason']})")
    request_when_ready(base, robot, "execute", {"task_id": task_id})
    return task_id


def until_state(base, robot, predicate, timeout, label, *, terminal=False):
    def advance(state):
        task = state["task"]
        if not terminal and task and task["state"] in TERMINAL:
            raise RuntimeError(f"{robot} ended before {label}: {task['state']}, {task['reason']}")
        return predicate(state)
    return wait_for(lambda: request(base, robot), advance, timeout, f"{robot} {label}")


def events(state):
    return [event["event"] for event in state["task"]["dynamic_events"]]


def near_obstacle(state, point, dog=False):
    dimensions = 2 if dog else 3
    return any(math.dist(item["center"][:dimensions], point[:dimensions]) < .8
               for item in state["dynamic_obstacles"]["obstacles"])


def wait_for_parked_truth(base):
    wait_for(lambda: request(base, "uav1"), lambda state: near_obstacle(state, PARKED),
             7, "parked obstacle update")


def cancel_active(base, robot):
    with suppress(URLError):
        task = request(base, robot)["task"]
        if task and task["state"] not in TERMINAL:
            request(base, robot, "cancel", {"task_id": task["id"]})


def inspect_sensor_hits(base, fixture):
    counts = {}
    positions = {"dog": [-2., -6., .45], "uav1": [-5.6, -5.3, .75]}
    for robot, point in positions.items():
        fixture.move(point)
        state = wait_for(lambda: request(base, robot), lambda s: near_obstacle(s, point, dog=robot == "dog"),
                         12, f"{robot} live sensor sees the test obstacle")
        counts[robot] = {"frames": state["dynamic_obstacles"]["frames"], "hits": state["dynamic_obstacles"]["count"]}
        print(f"sensor: {robot} sees the moved Gazebo model ({counts[robot]['hits']} occupied cells)", flush=True)
        fixture.move(PARKED)
        wait_for(lambda: request(base, robot), lambda s: not near_obstacle(s, point, dog=robot == "dog"),
                 9, f"{robot} clears old sensor observations")
    return counts


def run_crossing(base, fixture):
    robot = "dog"
    start = located(request(base, robot), robot)
    goal = [start[0] + 1.9, start[1], .5]
    obstacle = [start[0] + 1.4, start[1], .45]
    fixture.move([obstacle[0], obstacle[1] - 2.5, obstacle[2]])
    task_id = submit(base, robot, goal)
    try:
        until_state(base, robot, lambda state: located(state, robot)[0] - start[0] > .10, 35, "actual motion")
        fixture.move(obstacle)
        stopped = until_state(base, robot, lambda state: "dynamic_wait" in events(state),
                              9, "waiting for crossing obstacle")
        require(near_obstacle(stopped, obstacle, dog=True), "Go2 wait did not match the crossing obstacle")
        require(math.dist(located(stopped, robot)[:2], obstacle[:2]) > .75, "Go2 was too close at the stop")
        fixture.move([obstacle[0], obstacle[1] + 2.5, obstacle[2]])
        until_state(base, robot, lambda state: "dynamic_resumed" in events(state), 12, "resume after crossing")
        fixture.move(PARKED)
        end = until_state(base, robot, lambda state: state["task"]["state"] in TERMINAL,
                          100, "completion", terminal=True)
        task = end["task"]
        require(task["state"] == "succeeded" and task["id"] == task_id and task["replan_count"] == 0,
                f"Go2 did not finish the original route: {task['reason']}")
        return {"task_id": task_id, "error_m": task["error_m"], "events": task["dynamic_events"],
                "clearance_at_wait_m": math.dist(located(stopped, robot)[:2], obstacle[:2]) - .71}
    finally:
        cancel_active(base, robot)
        fixture.move(PARKED)


def run_detour(base, fixture):
    robot = "uav1"
    goal = [-4., 1., 3.6]
    obstacle = [-4., -1.6, 3.2]
    task_id = submit(base, robot, goal)
    try:
        until_state(base, robot, lambda state: located(state, robot)[2] > 2.55, 80, "airborne before blockage")
        fixture.move(obstacle)
        blocked = until_state(base, robot, lambda state: "dynamic_wait" in events(state), 10, "waiting at blockage")
        require(near_obstacle(blocked, obstacle), "UAV1 wait did not match the persistent obstacle")
        revised = until_state(base, robot, lambda state: state["task"]["replan_count"] > 0, 22, "route revision")
        require(revised["task"]["id"] == task_id and revised["task"]["target"] == goal,
                "replanning changed task identity or goal")
        minimum = math.inf

        def collect(state):
            nonlocal minimum
            minimum = min(minimum, math.dist(located(state, robot), obstacle))
            return state["task"]["state"] in TERMINAL

        end = until_state(base, robot, collect, 120, "detour completion", terminal=True)
        task = end["task"]
        require(task["state"] == "succeeded", f"UAV1 detour failed: {task['reason']}")
        require(minimum > 1.01 and end["nav_state"] == 4, f"UAV1 clearance or Hold failed: {minimum}")
        return {"task_id": task_id, "goal": goal, "route": task["path"], "events": task["dynamic_events"],
                "replan_count": task["replan_count"], "minimum_obstacle_clearance_m": minimum - 1.01,
                "truth_error_m": math.dist(located(end, robot), goal), "hold_confirmed": True}
    finally:
        cancel_active(base, robot)
        fixture.move(PARKED)


def run_fail_stop(base, fixture, stale):
    robot = "uav1"
    start = located(request(base, robot), robot)
    goal = [start[0], start[1] - (1.8 if stale else 2.45), start[2]]
    task_id = submit(base, robot, goal)
    try:
        until_state(base, robot, lambda state: math.dist(start, located(state, robot)) > .14,
                    30, "actual motion before fault")
        if stale:
            fixture.remove()
            cause, timeout = "perception_stale", 12
        else:
            fixture.move(goal)
            cause, timeout = "dynamic_blocked", 54
        end = until_state(base, robot, lambda state: state["task"]["state"] in TERMINAL,
                          timeout, cause, terminal=True)
        task = end["task"]
        require(task["state"] == "failed" and task.get("stop_cause") == cause and task.get("stop_confirmed"),
                f"{robot}: expected {cause}, got {task['reason']}")
        require(end["nav_state"] == 4, "UAV1 did not enter Hold after the fault")
        return {"task_id": task_id, "cause": cause, "reason": task["reason"], "hold_confirmed": True,
                "events": task["dynamic_events"]}
    finally:
        cancel_active(base, robot)
        if fixture.created:
            fixture.move(PARKED)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--source", choices=("sensor", "truth"), required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    base = args.url.rstrip("/")
    fixture = Obstacle(args.run_dir)
    report = {"pass": False, "source": args.source}
    try:
        fixture.spawn()
        initialized = wait_ready(base)
        require(all(state["dynamic_obstacles"]["source"] == args.source for state in initialized.values()),
                "verify CLICK_NAV_DYNAMIC_SOURCE matches the requested test")
        report["map_id"] = initialized["dog"]["map_id"]
        report["initial_source_frames"] = {robot: state["dynamic_obstacles"]["frames"]
                                           for robot, state in initialized.items()}
        print(f"{args.source}: all four obstacle inputs are fresh", flush=True)
        if args.source == "sensor":
            report["live_hits"] = inspect_sensor_hits(base, fixture)
            print("sensor: Go2 lidar and PX4 3D lidar each detected the moved Gazebo model", flush=True)
        report["crossing"] = run_crossing(base, fixture)
        print(f"{args.source}: Go2 yielded and finished its original route", flush=True)
        report["detour"] = run_detour(base, fixture)
        print(f"{args.source}: PX4 replanned, finished and confirmed Hold", flush=True)
        if args.source == "truth":
            wait_for_parked_truth(base)
            report["blocked_goal"] = run_fail_stop(base, fixture, stale=False)
            print("truth: blocked goal timed out safely in Hold", flush=True)
            wait_for_parked_truth(base)
            report["stale_input"] = run_fail_stop(base, fixture, stale=True)
            print("truth: stale obstacle input failed safely in Hold", flush=True)
        report["pass"] = True
    except Exception as exc:
        report["failure"] = str(exc)
        raise
    finally:
        with suppress(RuntimeError, subprocess.SubprocessError):
            fixture.remove()
        output = args.output or args.run_dir / "dynamic_acceptance.json"
        output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
