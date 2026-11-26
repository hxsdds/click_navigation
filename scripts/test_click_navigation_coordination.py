#!/usr/bin/env python3
"""Exercise crossing, parallel motion, and link loss in a fresh fleet SITL run."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import suppress
from functools import partial
from itertools import combinations
import json
import math
from pathlib import Path
import threading
import time
from urllib.error import HTTPError, URLError

import rclpy
from px4_msgs.msg import VehicleCommand, VehicleStatus
from rclpy.executors import SingleThreadedExecutor

from test_click_navigation_dynamic import Obstacle, near_obstacle
from test_click_navigation_fleet import ROBOTS, TERMINAL, UAVS, request, require, wait_ready
from test_click_navigation_fleet_state import find_peer_process, paused, wait_for


def group_status(base, pool, robots=ROBOTS):
    return dict(zip(robots, pool.map(lambda robot: request(base, robot), robots)))


def xyz(state, robot):
    return state["pose"][:3] if robot == "dog" else state["truth_pose"]


def pair_clearance(states):
    values = []
    for first, second in combinations(ROBOTS, 2):
        a, b = xyz(states[first], first), xyz(states[second], second)
        if first == "dog":
            vertical = max(.15 - b[2], b[2] - .9, 0.)
            values.append(math.hypot(math.dist(a[:2], b[:2]), vertical) - 1.)
        else:
            values.append(math.dist(a, b) - 1.3)
    return min(values)


def send(base, robot, endpoint, data):
    deadline = time.monotonic() + 12.
    while True:
        try:
            return request(base, robot, endpoint, data)
        except HTTPError as exc:
            detail = json.load(exc)["error"]
            if exc.code != 409 or "stale" not in detail or time.monotonic() >= deadline:
                raise RuntimeError(f"{robot} {endpoint}: {detail}") from exc
            time.sleep(.2)


def start_group(base, pool, goals):
    def preview(item):
        robot, point = item
        status = request(base, robot)
        goal = dict(zip(("x", "y", "z"), point), map_id=status["map_id"], frame="map", execute=False)
        task_id = send(base, robot, "goal", goal)["task_id"]
        task = wait_for(lambda: request(base, robot)["task"], lambda t: t["state"] != "planning", 30, "preview")
        require(task["state"] == "preview", f"{robot}: {task['reason']}")
        return robot, task_id

    identifiers = dict(pool.map(preview, goals.items()))
    list(pool.map(lambda item: send(base, item[0], "execute", {"task_id": item[1]}), identifiers.items()))
    return identifiers


def assert_task(states, identifiers):
    for robot, identifier in identifiers.items():
        task = states[robot]["task"]
        require(task["id"] == identifier, f"{robot}: task ID changed")
        require(task["state"] not in TERMINAL or task["state"] == "succeeded",
                f"{robot}: {task['state']} ({task['reason']})")


def finish_group(base, pool, identifiers, initial, *, crossing=False, expect_simultaneous=True):
    deadline = time.monotonic() + (160 if crossing else 100)
    clearances = []
    simultaneous = []
    yielding = {}
    previous = initial
    while time.monotonic() < deadline:
        states = group_status(base, pool)
        assert_task(states, identifiers)
        clearance = pair_clearance(states)
        clearances.append(clearance)
        require(clearance > .10, f"sampled fleet clearance too small: {clearance:.3f} m")
        moving = sorted(robot for robot in identifiers
                        if states[robot]["task"]["state"] == "executing"
                        and math.dist(xyz(states[robot], robot), xyz(initial[robot], robot)) > .10
                        and math.dist(xyz(states[robot], robot), xyz(previous[robot], robot)) > .009)
        if len(moving) > len(simultaneous):
            simultaneous = moving
        for robot in identifiers:
            task = states[robot]["task"]
            for event in task["coordination"]["events"]:
                if event["event"] == "yielding":
                    yielding[robot] = event["blockers"]
        if all(states[robot]["task"]["state"] == "succeeded" for robot in identifiers):
            break
        previous = states
        time.sleep(.24)
    else:
        raise RuntimeError(f"missions timed out: {identifiers}")
    tasks = {robot: states[robot]["task"] for robot in identifiers}
    if crossing:
        candidates = [(robot, peer) for robot, blockers in yielding.items() for peer in blockers if peer in identifiers]
        require(len(candidates) == 1 and len(simultaneous) < 2, f"crossing was not serialized: {yielding}")
        waiter, winner = candidates[0]
        admission = {robot: next(event["monotonic"] for event in task["coordination"]["events"]
                                 if event["event"] == "admitted") for robot, task in tasks.items()}
        released = next(event["monotonic"] for event in tasks[winner]["coordination"]["events"]
                        if event["event"] == "released")
        require(admission[waiter] >= released, "crossing waiter moved before the winner's confirmed release")
    elif expect_simultaneous:
        require(simultaneous == sorted(identifiers), f"not all requested devices moved in one interval: {simultaneous}")
    return {"tasks": {robot: {"id": tasks[robot]["id"], "error_m": tasks[robot]["error_m"],
                              "coordination": tasks[robot]["coordination"]} for robot in identifiers},
            "yielding": yielding, "simultaneous_motion": simultaneous,
            "minimum_sampled_clearance_m": min(clearances), "clearance_samples": len(clearances)}


def verify_early_release(base, pool, initial):
    third = "uav3"
    goal = {"x": -7.528, "y": 21.780, "z": 6., "frame": "map",
            "map_id": initial[third]["map_id"], "execute": False}
    task_id = send(base, third, "goal", goal)["task_id"]
    preview = wait_for(lambda: request(base, third)["task"], lambda t: t["state"] != "planning", 30, "UAV3 preview")
    require(preview["state"] == "preview" and not preview.get("execute_attempt"), f"unexpected preview: {preview['reason']}")

    identifiers = start_group(base, pool, {"uav1": [15.862, -5.128, 6.], "uav2": [-37.074, -11.432, 6.]})
    wait_for(lambda: request(base, "uav1"), lambda s: s["task"]["state"] == "executing"
             and math.dist(xyz(s, "uav1"), xyz(initial["uav1"], "uav1")) > .30, 45, "UAV1 movement after UAV3 preview")
    send(base, third, "execute", {"task_id": task_id})
    identifiers[third] = task_id

    clearances = []
    states_at_admission = None
    deadline = time.monotonic() + 240
    while time.monotonic() < deadline:
        states = group_status(base, pool)
        assert_task(states, identifiers)
        clearance = pair_clearance(states)
        require(clearance > .10, f"sampled fleet clearance too small: {clearance:.3f} m")
        clearances.append(clearance)
        if states_at_admission is None and states[third]["task"]["state"] == "executing":
            states_at_admission = {robot: states[robot]["task"]["state"] for robot in identifiers}
        if all(states[r]["task"]["state"] == "succeeded" for r in identifiers):
            break
        time.sleep(.24)
    else:
        raise RuntimeError("The early-release flights did not finish")

    tasks = {robot: states[robot]["task"] for robot in identifiers}
    leader = tasks["uav1"]["coordination"]["events"]
    follower = tasks[third]["coordination"]["events"]
    require(any(e["event"] == "yielding" and "uav1" in e["blockers"] for e in follower), "UAV3 did not yield to UAV1")
    admitted = next(e["monotonic"] for e in follower if e["event"] == "admitted")
    finished = next(e["monotonic"] for e in leader if e["event"] == "released")
    require(any(e["event"] == "prefix_released" and e["monotonic"] <= admitted for e in leader)
            and admitted < finished, "UAV3 did not start after a partial release and before UAV1 finished")
    require(states_at_admission is not None and all(value == "executing" for value in states_at_admission.values()),
            f"expected all three flights to be active at UAV3 admission: {states_at_admission}")
    return {"uav3_preview_kept_after_uav1_moved_m": .30, "states_at_uav3_admission": states_at_admission,
            "uav3_admitted_before_uav1_finished_s": finished - admitted,
            "minimum_sampled_clearance_m": min(clearances), "clearance_samples": len(clearances),
            "tasks": {robot: {"id": task["id"], "state": task["state"], "error_m": task["error_m"]}
                      for robot, task in tasks.items()}}


def verify_fault(base, pool, run_dir):
    initial = group_status(base, pool)
    moving = ("uav1", "uav2")
    goals = {robot: [*xyz(initial[robot], robot)[:2], xyz(initial[robot], robot)[2] + 1.4] for robot in moving}
    identifiers = start_group(base, pool, goals)
    wait_for(lambda: group_status(base, pool),
             lambda states: all(states[robot]["task"]["state"] == "executing"
                                and math.dist(xyz(initial[robot], robot), xyz(states[robot], robot)) > .08 for robot in moving),
             30, "two active aircraft before link loss")
    with paused(find_peer_process(run_dir)):
        since = time.monotonic()
        latest = wait_for(lambda: group_status(base, pool, moving),
                          lambda states: all(states[robot]["task"]["state"] in TERMINAL for robot in moving),
                          12, "fleet stop confirmations")
        for robot in moving:
            task = latest[robot]["task"]
            require(task["id"] == identifiers[robot] and task["state"] == "failed"
                    and task.get("stop_cause") == "fleet_state_expired" and task.get("stop_confirmed")
                    and latest[robot]["nav_state"] == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER,
                    f"{robot}: unexpected fault outcome {task['reason']}")
            require(task["coordination"]["phase"] == "released", f"{robot}: confirmed hold did not release the reservation")
        confirmed_s = time.monotonic() - since
    recovered = wait_ready(base)
    require(all(recovered[robot]["task"]["state"] == "failed" and recovered[robot]["task"]["id"] == identifiers[robot]
                for robot in moving), "a failed mission resumed on reconnect")
    # A new request after reconnect must be independently admitted and finish.
    state = recovered["uav1"]
    restart = start_group(base, pool, {"uav1": [*xyz(state, "uav1")[:2], xyz(state, "uav1")[2] + .65]})
    return {"stopped": list(moving), "hold_confirmed_s": confirmed_s, "old_tasks_resumed": False,
            "recovery": finish_group(base, pool, restart, recovered)}


def verify_blockage(base, pool, run_dir):
    fixture = Obstacle(run_dir)
    fixture.spawn()
    try:
        initial = group_status(base, pool)
        altitude = xyz(initial["uav1"], "uav1")[2]
        second = xyz(initial["uav2"], "uav2")
        goals = {"uav1": [-4., .8, altitude], "uav2": [*second[:2], second[2] + 2.4]}
        identifiers = start_group(base, pool, goals)

        def both_moving(states):
            assert_task(states, identifiers)
            return all(states[robot]["task"]["state"] == "executing"
                       and math.dist(xyz(initial[robot], robot), xyz(states[robot], robot)) > .10
                       for robot in identifiers)

        wait_for(lambda: group_status(base, pool), both_moving, 40, "two active routes before obstacle")
        point = [-4., -1.6, altitude]
        fixture.move(point)

        def new_route(states):
            assert_task(states, identifiers)
            task = states["uav1"]["task"]
            return task["replan_count"] > 0 and any(event["event"] == "route_updated"
                                                  for event in task["coordination"]["events"])

        revised = wait_for(lambda: group_status(base, pool), new_route, 28, "replanned route and new reservation")
        require(revised["uav1"]["task"]["target"] == goals["uav1"], "replanning changed the original goal")
        require(near_obstacle(revised["uav1"], point), "replanning did not match the sensor obstacle")
        result = finish_group(base, pool, identifiers, revised, expect_simultaneous=False)
        result["replan_count"] = revised["uav1"]["task"]["replan_count"]
        result["obstacle"] = point
        result["both_moving_when_blockage_started"] = True
        return result
    finally:
        fixture.remove()


def record_target(targets, robot, msg):
    targets[robot].add(msg.target_system)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8765")
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--parallel-only", action="store_true")
    parser.add_argument("--with-blockage", action="store_true")
    parser.add_argument("--early-release", action="store_true")
    args = parser.parse_args()
    base = args.url.rstrip("/")
    report = {"pass": False}
    rclpy.init(args=[])
    node = rclpy.create_node("fleet_coordination_acceptance")
    targets = {uav: set() for uav in UAVS}
    for uav in UAVS:
        node.create_subscription(VehicleCommand, f"/{uav}/fmu/in/vehicle_command",
                                 partial(record_target, targets, uav), 20)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    with ThreadPoolExecutor(max_workers=4) as pool:
        try:
            initial = wait_ready(base)
            require(all(state["coordination_mode"] == "concurrent" and state["task"] is None
                        for state in initial.values()), "requires a fresh fleet with concurrent coordination")
            report["map_id"] = initial["dog"]["map_id"]
            report["dynamic_source"] = (initial["dog"]["dynamic_obstacles"] or {}).get("source", "off")
            if args.early_release:
                report["early_release"] = verify_early_release(base, pool, initial)
                require(all(values == {UAVS[robot][0]} for robot, values in targets.items()),
                        f"command target isolation failed: {targets}")
                report["pass"] = True
                print("UAV3 retained its preview, yielded safely, and started before UAV1 finished", flush=True)
                return
            if not args.parallel_only:
                crossing_goals = {"uav1": [-7., -.5, 3.5], "uav2": [-4., -.5, 3.5]}
                identifiers = start_group(base, pool, crossing_goals)
                report["crossing"] = finish_group(base, pool, identifiers, initial, crossing=True)
                print("Two aircraft crossed the shared corridor in sequence and both reached the goal", flush=True)
            before = group_status(base, pool)
            dog = xyz(before["dog"], "dog")
            goals = {"dog": [dog[0] + 1.4, dog[1], .5]}
            for uav in UAVS:
                x, y, z = xyz(before[uav], uav)
                goals[uav] = [x, y, 4.0 if z < .8 else z + 1.9]
            identifiers = start_group(base, pool, goals)
            report["parallel"] = finish_group(base, pool, identifiers, before)
            print("All three PX4 aircraft and Go2 moved concurrently and reached their goals", flush=True)
            if not args.parallel_only:
                report["fault"] = verify_fault(base, pool, args.run_dir)
                print("Two active aircraft held on link loss; a fresh mission succeeded after recovery", flush=True)
            if args.with_blockage:
                require(report["dynamic_source"] == "sensor", "blockage test requires the default sensor input")
                report["blockage"] = verify_blockage(base, pool, args.run_dir)
                print("An aircraft replanned and replaced its reservation while another mission continued", flush=True)
            report["command_targets"] = {robot: sorted(values) for robot, values in targets.items()}
            require(all(values == {UAVS[robot][0]} for robot, values in targets.items()),
                    f"command target isolation failed: {targets}")
            report["pass"] = True
        except Exception as exc:
            report["failure"] = str(exc)
            raise
        finally:
            report["command_targets"] = {robot: sorted(values) for robot, values in targets.items()}
            (args.run_dir / "coordination_acceptance.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
            for robot in ROBOTS:
                with suppress(URLError):
                    task = request(base, robot)["task"]
                    if task and task["state"] not in TERMINAL:
                        request(base, robot, "cancel", {"task_id": task["id"]})
            executor.shutdown()
            thread.join(timeout=2)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
