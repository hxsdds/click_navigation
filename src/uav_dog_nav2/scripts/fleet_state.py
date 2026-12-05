"""Fleet telemetry exchanged by the ROS 2 navigation processes in one SITL host."""

import json
import math

import numpy as np
from click_nav_core import CELL, ORIGIN


STATE_PERIOD_S = .2
STATE_TTL_S = 1.5
HORIZON_S = 3.
POINT_STEP_S = .5
MAX_STATIC_CELLS = 8
MAX_PACKET_CHARS = 8192
FUTURE_TOLERANCE_S = .1
TASK_STATES = {
    "idle", "planning", "preview", "queued", "executing", "stopping", "cancelling",
    "succeeded", "failed", "cancelled", "rejected",
}


def state_topic(robot_id):
    return f"/fleet/{robot_id}/state"


def trajectory_preview(pose, waypoints, speed, vertical_speed):
    """Sample a bounded look-ahead along the active route in map coordinates."""
    point = list(pose)
    targets = iter(waypoints)
    target = next(targets, None)
    preview = [[0., *point]]
    for index in range(1, round(HORIZON_S / POINT_STEP_S) + 1):
        remaining = POINT_STEP_S
        while target is not None and remaining > 1e-8:
            duration = max(math.dist(point, target) / speed, abs(point[2] - target[2]) / vertical_speed)
            if duration <= remaining:
                point = list(target)
                remaining -= duration
                target = next(targets, None)
            else:
                ratio = remaining / duration
                point = [a + ratio * (b - a) for a, b in zip(point, target)]
                break
        preview.append([index * POINT_STEP_S, *point])
    return preview


def obstacle_summary(grid, pose):
    """Report self occupancy and a small local sample of the frozen map."""
    dog = grid.platform == "dog"
    obstacles = [{"source": "robot_body", "center": list(pose), "radius_m": .35 if dog else .65}]
    radius = 2.
    position = np.asarray(pose)
    search_position = position.copy()
    if dog:
        search_position[2] = .45
    low = np.maximum(0, grid.index(search_position - radius))
    high = np.minimum(grid.states.shape, np.asarray(grid.index(search_position + radius)) + 1)
    if np.any(high <= low):
        return obstacles
    sx, sy, sz = (slice(int(a), int(b)) for a, b in zip(low, high))
    if dog:
        ground = grid.ground_states if grid.ground_states is not None else grid.states[:, :, 1]
        cells = np.argwhere(ground[sx, sy] == 2) + low[:2]
        cells = np.column_stack((cells, np.full(len(cells), 1)))
    else:
        cells = np.argwhere(grid.states[sx, sy, sz] == 2) + low
    centers = getattr(grid, "origin", ORIGIN) + (cells + .5) * CELL
    distances = np.linalg.norm(centers - search_position, axis=1)
    for index in np.argsort(distances)[:MAX_STATIC_CELLS]:
        if distances[index] > radius:
            break
        obstacles.append({"source": "static_map", "center": centers[index].tolist(),
                          "radius_m": CELL * math.sqrt(3) / 2})
    return obstacles


def _number(value):
    return type(value) in (int, float) and -1e12 < value < 1e12


def _vector(value, size):
    return isinstance(value, list) and len(value) == size and all(_number(x) for x in value)


def _positive_int(value):
    return type(value) is int and 0 < value < 2**63


def _valid_packet(packet, robot_id, map_id):
    if not isinstance(packet, dict):
        return False
    session = packet.get("session_id")
    task_id = packet.get("task_id")
    mode = packet.get("mode")
    sampled_ns = packet.get("sampled_ns", packet.get("sent_ns"))
    mode_keys = {"fsm"} if robot_id == "dog" else {"arming_state", "nav_state"}
    if (type(packet.get("version")) is not int or packet["version"] != 1
            or packet.get("robot_id") != robot_id or packet.get("frame_id") != "map"
            or packet.get("map_id") != map_id
            or packet.get("platform") != ("dog" if robot_id == "dog" else "drone")
            or not isinstance(session, str) or not 0 < len(session) <= 64
            or (task_id is not None and (not isinstance(task_id, str) or not 0 < len(task_id) <= 64))
            or not all(_positive_int(packet.get(key)) for key in ("seq", "sent_ns", "sim_stamp_ns"))
            or not _positive_int(sampled_ns) or sampled_ns > packet["sent_ns"]
            or not isinstance(packet.get("state"), str) or packet["state"] not in TASK_STATES
            or not isinstance(mode, dict) or set(mode) != mode_keys
            or not all(value is None or type(value) is int for value in mode.values())
            or not _vector(packet.get("pose"), 3) or not _vector(packet.get("velocity"), 3)):
        return False
    path, obstacles = packet.get("trajectory"), packet.get("obstacles")
    if (not isinstance(path, list) or len(path) != round(HORIZON_S / POINT_STEP_S) + 1
            or not all(_vector(point, 4) and point[0] == i * POINT_STEP_S for i, point in enumerate(path))
            or path[0][1:] != packet["pose"]
            or not isinstance(obstacles, list) or not 1 <= len(obstacles) <= MAX_STATIC_CELLS + 1):
        return False
    for index, obstacle in enumerate(obstacles):
        if (not isinstance(obstacle, dict)
                or obstacle.get("source") != ("robot_body" if index == 0 else "static_map")
                or not _vector(obstacle.get("center"), 3) or not _number(obstacle.get("radius_m"))
                or not 0 < obstacle["radius_m"] <= 2):
            return False
    return obstacles[0]["center"] == packet["pose"]


class PeerState:
    """Reject delayed or replayed packets without renewing the previous lease."""

    def __init__(self, robot_id, map_id):
        self.robot_id = robot_id
        self.map_id = map_id
        self.packet = None
        self.expires_at = 0.
        self.received_age_s = None
        self.accepted = 0
        self.rejected = dict(invalid=0, stale=0, out_of_order=0)

    def receive(self, payload, wall_ns, now):
        packet = None
        if len(payload) <= MAX_PACKET_CHARS:
            try:
                packet = json.loads(payload)
            except (ValueError, RecursionError):
                pass
        if not _valid_packet(packet, self.robot_id, self.map_id):
            self.rejected["invalid"] += 1
            return
        delivery_age = (wall_ns - packet["sent_ns"]) / 1e9
        age = (wall_ns - packet.get("sampled_ns", packet["sent_ns"])) / 1e9
        if age >= STATE_TTL_S or delivery_age < -FUTURE_TOLERANCE_S:
            self.rejected["stale"] += 1
            return
        previous = self.packet
        if previous and (packet["sent_ns"] <= previous["sent_ns"]
                         or (packet["session_id"] == previous["session_id"]
                             and packet["seq"] <= previous["seq"])):
            self.rejected["out_of_order"] += 1
            return
        self.packet = packet
        self.received_age_s = max(0., delivery_age)
        self.expires_at = now + STATE_TTL_S - max(0., age)
        self.accepted += 1

    def fresh(self, now):
        return self.packet is not None and now < self.expires_at

    def snapshot(self, now):
        return {
            "status": "missing" if self.packet is None else "fresh" if self.fresh(now) else "stale",
            "last_receive_age_s": self.received_age_s,
            "age_s": max(0., STATE_TTL_S + now - self.expires_at) if self.packet is not None else None,
            "accepted": self.accepted,
            "rejected": dict(self.rejected),
            "packet": self.packet if self.fresh(now) else None,
        }
