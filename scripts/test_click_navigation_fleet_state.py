#!/usr/bin/env python3
"""Verify fleet communication and controlled stops in a fresh fleet SITL run."""

import argparse
from contextlib import contextmanager, suppress
import copy
import json
import math
import os
from pathlib import Path
import signal
import time
from urllib.error import HTTPError, URLError

import rclpy
from px4_msgs.msg import VehicleStatus
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from test_click_navigation_fleet import ROBOTS, TERMINAL, request, require, statuses, wait_ready


PEER = "uav3"
WITNESSES = tuple(robot for robot in ROBOTS if robot != PEER)


def wait_for(read, predicate, timeout, description):
    deadline = time.monotonic() + timeout
    value = None
    while time.monotonic() < deadline:
        value = read()
        if predicate(value):
            return value
        time.sleep(.10)
    raise RuntimeError(f"{description} timed out; last value: {str(value)[:900]}")


def find_peer_process(run_dir):
    """Only signal the traffic producer owned by the named fleet run."""
    expected_log = os.fsencode(run_dir.resolve() / "tasks" / PEER)
    matches = []
    for process in Path("/proc").glob("[0-9]*"):
        try:
            args = (process / "cmdline").read_bytes().split(b"\0")
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        if (b"src/uav_dog_nav2/scripts/click_navigation.py" in args and b"--fleet-state" in args
                and b"--log-dir" in args and args[args.index(b"--log-dir") + 1] == expected_log):
            matches.append(int(process.name))
    require(len(matches) == 1, f"expected one {PEER} navigation process for {run_dir}, found {matches}")
    return matches[0]


@contextmanager
def paused(pid):
    os.kill(pid, signal.SIGSTOP)
    try:
        yield
    finally:
        with suppress(ProcessLookupError):
            os.kill(pid, signal.SIGCONT)


def links(base):
    return {robot: request(base, robot)["fleet_links"][PEER] for robot in WITNESSES}


def verify_exchange(states):
    matrix = {}
    for receiver, state in states.items():
        expected = set(ROBOTS) - {receiver}
        require(set(state["fleet_links"]) == expected, f"{receiver}: incomplete peer list")
        matrix[receiver] = {}
        for sender, link in state["fleet_links"].items():
            packet = link["packet"]
            require(link["status"] == "fresh" and packet, f"{receiver}: {sender} unavailable")
            require((packet["robot_id"], packet["frame_id"], packet["map_id"]) ==
                    (sender, "map", state["map_id"]), f"{receiver}: invalid {sender} identity or map")
            require(math.dist(packet["pose"][:2], state["peer_poses"][sender][:2]) < .20,
                    f"{receiver}: {sender} state does not match independent odometry")
            require(packet["state"] == "idle" and len(packet["trajectory"]) == 7
                    and packet["obstacles"][0]["source"] == "robot_body",
                    f"{receiver}: {sender} payload incomplete")
            matrix[receiver][sender] = {
                "seq": packet["seq"], "receive_age_s": link["last_receive_age_s"],
                "pose": packet["pose"], "velocity": packet["velocity"],
                "state": packet["state"], "mode": packet["mode"],
                "trajectory_points": len(packet["trajectory"]), "obstacles": packet["obstacles"],
            }
    return matrix


def check_delivery(base, pid, publisher):
    with paused(pid):
        time.sleep(.18)
        previous = links(base)
        newest = max((link["packet"] for link in previous.values()), key=lambda packet: packet["seq"])
        delayed = copy.deepcopy(newest)
        delayed["seq"] += 1
        delayed["sent_ns"] = time.time_ns()
        delayed["sampled_ns"] = delayed["sent_ns"]
        time.sleep(.37)
        publisher.publish(String(data=json.dumps(delayed, allow_nan=False)))
        accepted = wait_for(
            lambda: links(base),
            lambda current: all(link["packet"] and link["packet"]["seq"] == delayed["seq"]
                                and link["last_receive_age_s"] >= .34 for link in current.values()),
            .70, "short delayed state delivery",
        )
        old_stamp = time.time_ns() - 2_000_000_000
        old = dict(newest, sent_ns=old_stamp, sampled_ns=old_stamp, seq=delayed["seq"] + 1)
        publisher.publish(String(data=json.dumps(newest, allow_nan=False)))
        time.sleep(.12)
        publisher.publish(String(data=json.dumps(old, allow_nan=False)))
        rejected = wait_for(
            lambda: links(base),
            lambda current: all(link["rejected"]["out_of_order"] > previous[robot]["rejected"]["out_of_order"]
                                and link["rejected"]["stale"] > previous[robot]["rejected"]["stale"]
                                for robot, link in current.items()),
            .70, "old and out-of-order state rejection",
        )
        expired = wait_for(lambda: links(base),
                           lambda current: all(link["status"] == "stale" and link["packet"] is None
                                               for link in current.values()),
                           2.1, "expiration based on publication time")
        require(all(link["accepted"] == accepted[robot]["accepted"] for robot, link in expired.items()),
                "rejected traffic renewed a peer state")
    wait_ready(base)
    return {
        "peer": PEER, "short_delay_receive_age_s": {robot: link["last_receive_age_s"] for robot, link in accepted.items()},
        "rejections": {robot: link["rejected"] for robot, link in rejected.items()},
        "expired_age_s": {robot: link["age_s"] for robot, link in expired.items()},
        "recovered": True,
    }


def preview(base, robot):
    state = request(base, robot)
    x, y = state["pose"][:2]
    point = [x + 1.5, y, .5] if robot == "dog" else [x, y + .55, 3.6]
    goal = dict(zip(("x", "y", "z"), point), map_id=state["map_id"], frame="map", execute=False)
    task_id = request(base, robot, "goal", goal)["task_id"]
    task = wait_for(lambda: request(base, robot)["task"],
                    lambda current: current["id"] == task_id and current["state"] != "planning", 30, f"{robot} preview")
    require(task["state"] == "preview", f"{robot}: preview failed: {task['reason']}")
    return task_id


def verify_single_mission(base, other_id):
    try:
        request(base, "dog", "execute", {"task_id": other_id})
    except HTTPError as exc:
        detail = json.load(exc)["error"]
        require("other platform is navigating" in detail, f"unexpected lease rejection: {detail}")
    else:
        raise RuntimeError("Go2 acquired a mission while UAV1 was executing")
    finally:
        request(base, "dog", "cancel", {"task_id": other_id})


def pose(state, robot):
    return state["pose"][:2] if robot == "dog" else state["truth_pose"]


def has_moving_intent(base, robot, task_id):
    witness = "uav2" if robot == "dog" else "dog"
    packet = request(base, witness)["fleet_links"][robot]["packet"]
    return (
        packet and packet["task_id"] == task_id and packet["state"] == "executing"
        and math.dist(packet["pose"], packet["trajectory"][-1][1:]) > .15
        and math.hypot(*packet["velocity"]) > .015
    )


def check_motion_loss(base, pid, robot):
    start = request(base, robot)
    task_id = preview(base, robot)
    dog = robot == "dog"
    other_preview = None if dog else preview(base, "dog")
    try:
        request(base, robot, "execute", {"task_id": task_id})
        if other_preview:
            verify_single_mission(base, other_preview)

        def moving(state):
            task = state["task"]
            require(task["state"] not in TERMINAL, f"{robot}: ended before loss injection: {task['reason']}")
            reached = (math.dist(pose(start, robot), pose(state, robot)) > .09
                       if dog else state["truth_pose"][2] > 1.45)
            return reached and has_moving_intent(base, robot, task_id)

        wait_for(lambda: request(base, robot), moving, 65, f"{robot} actual motion and shared intent")
        with paused(pid):
            cut = time.monotonic()
            last = wait_for(lambda: request(base, robot),
                            lambda state: state["task"]["state"] != "executing", 3.5, f"{robot} loss reaction")
            reaction = time.monotonic() - cut
            require(last["fleet_links"][PEER]["status"] == "stale" and PEER in last["peer_poses"],
                    f"{robot}: loss injection also removed independent odometry")
            require(last["task"].get("stop_cause") == "fleet_state_expired", f"{robot}: stop cause was {last['task']}")
            stopped = wait_for(lambda: request(base, robot), lambda state: state["task"]["state"] in TERMINAL,
                               18, f"{robot} stop confirmation")
            require(stopped["task"]["state"] == "failed" and stopped["task"]["stop_confirmed"],
                    f"{robot}: stop not confirmed: {stopped['task']['reason']}")
            require(not stopped["ready"], f"{robot}: allowed a mission while disconnected")
            if dog:
                require(stopped["fsm"] == 5, "Go2 exited trot during a communication-only stop")
            else:
                require(stopped["nav_state"] == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
                        and stopped["arming_state"] == VehicleStatus.ARMING_STATE_ARMED,
                        "UAV1 did not confirm airborne Hold")
            time.sleep(1.)
            after = request(base, robot)
            drift = math.dist(pose(stopped, robot), pose(after, robot))
            require(drift < (.04 if dog else .30), f"{robot}: post-stop drift {drift:.3f} m")
        recovered = wait_ready(base)[robot]
        require(recovered["task"]["id"] == task_id and recovered["task"]["state"] == "failed",
                f"{robot}: mission automatically resumed after restoring the link")
        return {"robot": robot, "task_id": task_id, "reaction_s": reaction, "stop_confirmed": True,
                "post_stop_drift_m": drift, "recovered_without_resuming": True,
                "single_mission_lock_checked": other_preview is not None,
                "stop_pose": pose(stopped, robot), "stop_reason": stopped["task"]["reason"]}
    finally:
        with suppress(URLError):
            task = request(base, robot)["task"]
            if task and task["id"] == task_id and task["state"] not in TERMINAL:
                request(base, robot, "cancel", {"task_id": task_id})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--run-dir", type=Path, required=True)
    args = parser.parse_args()
    base = args.url.rstrip("/")
    report = {"pass": False, "stops": []}
    rclpy.init(args=[])
    node = rclpy.create_node("fleet_state_acceptance")
    qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE)
    publisher = node.create_publisher(String, f"/fleet/{PEER}/state", qos)
    try:
        states = wait_ready(base)
        pid = find_peer_process(args.run_dir)
        report["map_id"] = states["dog"]["map_id"]
        report["exchange"] = verify_exchange(states)
        print("All 12 directed DDS state links verified", flush=True)
        wait_for(publisher.get_subscription_count, lambda count: count >= 3, 8, "DDS test publisher discovery")
        report["delivery"] = check_delivery(base, pid, publisher)
        print("Short delay, stale data, out-of-order traffic and reconnection verified", flush=True)
        for robot in ("uav1", "dog"):
            result = check_motion_loss(base, pid, robot)
            report["stops"].append(result)
            print(f"{robot}: loss detected in {result['reaction_s']:.2f} s, controlled stop verified", flush=True)
        report["pass"] = True
    except Exception as exc:
        report["failure"] = str(exc)
        raise
    finally:
        (args.run_dir / "fleet_state_acceptance.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
