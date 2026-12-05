"""Four-robot Gazebo/SITL motion gate for an unactivated map."""

from concurrent.futures import ThreadPoolExecutor
import contextlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import Request, urlopen
import uuid

from navigation_map_runtime import ROBOTS, ROOT, read_json


def request(base, robot, action="status", payload=None):
    url = f"{base}/{robot}/api/{action}"
    body = json.dumps(payload).encode() if payload is not None else None
    with urlopen(Request(url, data=body, headers={"Content-Type": "application/json"}), timeout=5) as response:
        return json.load(response)


def wait_for(read, accepts, timeout, label):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            last = read()
            if accepts(last):
                return last
        except OSError as exc:
            last = str(exc)
        time.sleep(.25)
    raise RuntimeError(f"{label} timed out: {str(last)[:450]}")


def smoke_candidate(manifest, sites, map_id, output, port):
    env = os.environ.copy()
    env.pop("CLICK_NAV_KNOWN_GRID", None)
    env.pop("CLICK_NAV_DOG_START_YAW", None)
    env.update(CLICK_NAV_MAP_MANIFEST=str(manifest), CLICK_NAV_PORT=str(port), CLICK_NAV_GUI="false",
               CLICK_NAV_DYNAMIC_SOURCE="sensor", CLICK_NAV_FLEET_MODE="concurrent",
               CLICK_NAV_STATIC_ECHO_FILTER="auto", GZ_PARTITION=f"map_import_{uuid.uuid4().hex}",
               PYTHONDONTWRITEBYTECODE="1")
    env.setdefault("ROS_DOMAIN_ID", "79")
    base = f"http://127.0.0.1:{port}"
    log = output / "sitl.log"
    result = {"map_id": map_id, "pass": False, "source": "sensor", "mode": "concurrent",
              "ros_domain_id": env["ROS_DOMAIN_ID"], "sites": sites, "robots": {},
              "wind_policy": "calm" if read_json(manifest).get("runtime_calm_wind") is True else "scene"}
    with log.open("w", encoding="utf-8") as stream:
        process = subprocess.Popen(["bash", "scripts/start_click_navigation.sh", "fleet"], cwd=ROOT,
                                   env=env, stdin=subprocess.DEVNULL, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            def states():
                if process.poll() is not None:
                    raise RuntimeError(f"candidate launcher exited; see {log}")
                return {robot: request(base, robot) for robot in ROBOTS}

            ready = wait_for(states, lambda all_states: all(s["ready"] for s in all_states.values()),
                             180, "candidate fleet readiness")
            for robot, status in ready.items():
                sensor = status["dynamic_obstacles"]
                if (status["map_id"] != map_id or status["robot_id"] != robot or status["task"] is not None
                        or status["coordination_mode"] != "concurrent" or not sensor
                        or sensor["source"] != "sensor" or not sensor["fresh"]
                        or sensor["static_filter"] != "ray_match"):
                    raise RuntimeError(f"{robot} did not load the candidate map and fresh sensors")
                actual = status["pose"][:2] if robot == "dog" else status["truth_pose"][:2]
                if math.dist(actual, sites[robot]["spawn"][:2]) > .25:
                    raise RuntimeError(f"{robot} spawned at {actual}")
                if request(base, robot, "map")["map_id"] != map_id:
                    raise RuntimeError(f"{robot} web map ID differs from candidate")

            def preview(robot):
                goal = dict(zip(("x", "y", "z"), sites[robot]["goal"]))
                goal.update(map_id=map_id, frame="map", execute=False)
                task_id = request(base, robot, "goal", goal)["task_id"]
                state = wait_for(lambda: request(base, robot)["task"],
                                 lambda task: task and task["id"] == task_id and task["state"] != "planning",
                                 35, f"{robot} preview")
                if state["state"] != "preview":
                    raise RuntimeError(f"{robot}: {state['reason']}")
                return task_id

            with ThreadPoolExecutor(max_workers=4) as pool:
                identifiers = dict(zip(ROBOTS, pool.map(preview, ROBOTS)))
            for robot, task_id in identifiers.items():
                request(base, robot, "execute", {"task_id": task_id})

            def completed(latest):
                finished = True
                for robot, state in latest.items():
                    task = state["task"]
                    if task["id"] != identifiers[robot] or task["state"] in {"failed", "rejected", "cancelled"}:
                        raise RuntimeError(f"{robot} failed candidate motion: {task['reason']}")
                    if task["state"] != "succeeded":
                        finished = False
                        continue
                    actual = state["pose"][:2] if robot == "dog" else state["truth_pose"]
                    error = math.dist(actual, sites[robot]["goal"])
                    limit = .35 if robot == "dog" else .5
                    if error >= limit or (robot != "dog" and state["nav_state"] != 4):
                        raise RuntimeError(f"{robot} motion completion failed position or Hold check: {error:.3f} m")
                    result["robots"][robot] = {"task_id": task["id"], "position": actual,
                                               "error_m": error, "hold_confirmed": robot != "dog"}
                return finished

            wait_for(states, completed, 210, "candidate four-robot motion")
            result["pass"] = True
        except (RuntimeError, OSError, ValueError, KeyboardInterrupt) as exc:
            result["failure"] = str(exc)
            raise
        finally:
            if process.poll() is None:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=55)
                except subprocess.TimeoutExpired:
                    result["pass"] = False
                    result["failure"] = "candidate launcher did not stop within the cleanup budget"
            for line in log.read_text(encoding="utf-8").splitlines():
                if line.startswith("Run logs: "):
                    result["run_dir"] = line[len("Run logs: "):]
            (output / "sitl_acceptance.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    if not result["pass"]:
        raise RuntimeError(result["failure"])
    return result
