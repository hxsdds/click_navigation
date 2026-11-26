#!/usr/bin/env python3
"""Verify sequential missions and command isolation in a fresh fleet SITL run."""

import argparse
from contextlib import suppress
from functools import partial
import json
import math
from pathlib import Path
import time
from urllib.request import Request, urlopen

import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus


UAVS = {"uav1": (1, -4.), "uav2": (2, -7.), "uav3": (3, -1.)}
ROBOTS = ("dog", *UAVS)
TERMINAL = {"succeeded", "failed", "rejected", "cancelled"}
CONTROL_TOPICS = {
    "offboard_control_mode": OffboardControlMode,
    "trajectory_setpoint": TrajectorySetpoint,
    "vehicle_command": VehicleCommand,
}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def request(base, robot, path="status", data=None):
    body = json.dumps(data).encode() if data is not None else None
    req = Request(f"{base}/{robot}/api/{path}", data=body, headers={"Content-Type": "application/json"})
    with urlopen(req, timeout=5) as response:
        return json.load(response)


def statuses(base):
    return {robot: request(base, robot) for robot in ROBOTS}


def wait_ready(base):
    deadline = time.monotonic() + 120
    detail = None
    while time.monotonic() < deadline:
        try:
            current = statuses(base)
            if all(state["ready"] for state in current.values()):
                return current
            detail = {robot: state["ready_reason"] for robot, state in current.items() if not state["ready"]}
        except OSError as exc:
            detail = str(exc)
        time.sleep(1)
    raise RuntimeError(f"fleet readiness timed out: {detail}")


def physical_pose(robot, state):
    return state["pose"][:2] if robot == "dog" else state["truth_pose"]


def verify_ready(base, current):
    require(len({state["map_id"] for state in current.values()}) == 1, "fleet map mismatch")
    for robot, state in current.items():
        require(state["robot_id"] == robot and state["frame"] == "map", f"{robot}: identity or frame mismatch")
        expected_peers = set(ROBOTS) - {robot}
        require(set(state["peer_poses"]) == expected_peers, f"{robot}: incomplete peer positions")
        require(state["task"] is None, f"{robot}: acceptance requires a fresh run")
        with urlopen(f"{base}/{robot}/", timeout=5) as response:
            require(response.headers.get_content_type() == "text/html", f"{robot}: navigation page unavailable")
    for robot, (system_id, x) in UAVS.items():
        state = current[robot]
        require(state["px4_system_id"] == system_id and state["px4_namespace"] == robot,
                f"{robot}: unexpected PX4 identity")
        require(state["arming_state"] == VehicleStatus.ARMING_STATE_DISARMED, f"{robot}: already armed")
        require(math.dist(state["truth_pose"], [x, -4., 0.]) < .15, f"{robot}: wrong spawn: {state['truth_pose']}")
    require(request(base, "drone")["robot_id"] == "uav1", "legacy /drone/ alias does not reach uav1")


def run_mission(base, robot, before, node, traffic, result):
    state = before[robot]
    x, y = state["pose"][:2]
    dog = robot == "dog"
    coordinates = [x + .9, y, .5] if dog else [x, y + .45, 2.7]
    goal = dict(zip(("x", "y", "z"), coordinates), frame="map", map_id=state["map_id"], execute=False)
    task_id = request(base, robot, "goal", goal)["task_id"]
    result.update(robot=robot, goal=coordinates, task_id=task_id)
    deadline = time.monotonic() + 35
    while time.monotonic() < deadline:
        task = request(base, robot)["task"]
        if task["id"] == task_id and task["state"] != "planning":
            require(task["state"] == "preview", f"{robot}: preview rejected: {task['reason']}")
            break
        time.sleep(.2)
    else:
        raise RuntimeError(f"{robot}: preview timed out")
    peers = set(ROBOTS) - {robot}
    result["max_peer_drift_m"] = {peer: 0. for peer in sorted(peers)}
    for history in traffic.values():
        history.clear()
    command_window_start = time.time_ns()
    request(base, robot, "execute", {"task_id": task_id})
    try:
        deadline = time.monotonic() + 95
        armed = False
        while time.monotonic() < deadline:
            until = time.monotonic() + .2
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.02)
            current = statuses(base)
            selected = current[robot]
            task = selected["task"]
            result["state"], result["reason"] = task["state"], task["reason"]
            armed |= selected["arming_state"] == VehicleStatus.ARMING_STATE_ARMED
            for peer in peers:
                start, now = before[peer], current[peer]
                drift = math.dist(physical_pose(peer, start), physical_pose(peer, now))
                limits = result["max_peer_drift_m"]
                limits[peer] = max(limits[peer], drift)
                require(drift < .30, f"{robot}: {peer} moved {drift:.3f} m")
                peer_state_keys = ("arming_state", "nav_state", "task", "fsm")
                require(all(now[key] == start[key] for key in peer_state_keys),
                        f"{robot}: {peer} unexpectedly changed mode, arming, task or gait state")
            if task["state"] in TERMINAL:
                break
        else:
            raise RuntimeError(f"{robot}: mission timed out")
        require(task["state"] == "succeeded", f"{robot}: mission {task['state']}: {task['reason']}")
        command_window_end = time.time_ns()
        # Drain callbacks after the terminal HTTP response. DDS source timestamps
        # distinguish previous-flight samples queued before this mission began.
        drain_until = time.monotonic() + .35
        while time.monotonic() < drain_until:
            rclpy.spin_once(node, timeout_sec=.02)
        mission_traffic = {
            uav: [(topic, target) for topic, target, stamp in events
                  if command_window_start <= stamp <= command_window_end]
            for uav, events in traffic.items()
        }
        result["control_samples"] = {
            uav: {topic: sum(event[0] == topic for event in events) for topic in CONTROL_TOPICS}
            for uav, events in mission_traffic.items()
        }
        require(all(not events for uav, events in mission_traffic.items() if uav != robot),
                f"{robot}: control traffic was published for another aircraft")
        if dog:
            result["odom_error_m"] = math.dist(selected["pose"][:2], coordinates[:2])
            result["distance_m"] = math.dist(selected["pose"][:2], state["pose"][:2])
            require(result["odom_error_m"] < .35 and result["distance_m"] > .5,
                    "dog: short route or final error did not meet the motion criterion")
            print(f"dog: stopped, odometry error {result['odom_error_m']:.3f} m, no PX4 control traffic", flush=True)
        else:
            result["truth_error_m"] = math.dist(selected["truth_pose"], coordinates)
            result["command_targets"] = sorted({target for topic, target in mission_traffic[robot] if topic == "vehicle_command"})
            result["hold_confirmed"] = selected["nav_state"] == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
            require(armed and result["hold_confirmed"], f"{robot}: arming or Hold was not confirmed")
            require(result["truth_error_m"] < .5, f"{robot}: truth error exceeds .5 m")
            require(all(result["control_samples"][robot].values()), f"{robot}: missing command samples")
            require(result["command_targets"] == [UAVS[robot][0]], f"{robot}: wrong command target system")
            print(f"{robot}: Hold confirmed, truth error {result['truth_error_m']:.3f} m, control isolated", flush=True)
    finally:
        with suppress(OSError):
            task = request(base, robot)["task"]
            if task and task["id"] == task_id and task["state"] not in TERMINAL:
                request(base, robot, "cancel", {"task_id": task_id})


def record_traffic(events, topic, message, info):
    events.append((topic, getattr(message, "target_system", None), info["source_timestamp"]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    base = args.url.rstrip("/")
    report = {"pass": False, "missions": []}
    rclpy.init(args=[])
    node = rclpy.create_node("click_navigation_fleet_acceptance")
    traffic = {uav: [] for uav in UAVS}
    try:
        for uav, events in traffic.items():
            for topic, message_type in CONTROL_TOPICS.items():
                node.create_subscription(message_type, f"/{uav}/fmu/in/{topic}",
                                         partial(record_traffic, events, topic), 50)
        initial = wait_ready(base)
        verify_ready(base, initial)
        report["map_id"] = initial["dog"]["map_id"]
        report["initial"] = {robot: {key: state[key] for key in ("ready", "pose", "truth_pose", "px4_system_id", "peer_ids")}
                             for robot, state in initial.items()}
        print("Go2 and all three PX4 instances ready on a shared map", flush=True)
        for robot in (*UAVS, "dog"):
            result = {}
            report["missions"].append(result)
            run_mission(base, robot, statuses(base), node, traffic, result)
        report["pass"] = True
    except Exception as exc:
        report["failure"] = str(exc)
        raise
    finally:
        args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
