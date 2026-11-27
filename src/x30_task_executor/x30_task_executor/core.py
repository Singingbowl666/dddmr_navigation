"""ROS-independent validation, route expansion, and ground projection."""
from dataclasses import dataclass
import copy
import json
import math

import numpy as np
from scipy.spatial import cKDTree


def load_task(path):
    with open(path, encoding="utf-8") as stream:
        payload = json.load(stream)
    if not isinstance(payload, dict):
        raise ValueError("Task JSON must be an object")
    if "success" in payload and payload["success"] is not True:
        raise ValueError("Task generation failed: " + str(payload.get("err_msg", "unknown error")))
    task = payload.get("task", payload)
    if not isinstance(task, dict):
        raise ValueError("Missing task object")
    return task


def number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(label + " must be a finite number")
    return float(value)


def position(value, label):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(label + " must contain x/y/z")
    return [number(v, label) for v in value]


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def normalized_quaternion(value, label="q"):
    """Read JSON [qw,qx,qy,qz], preserving its full 3D rotation."""
    if not isinstance(value, list) or len(value) != 4:
        raise ValueError(label + " must contain [qw, qx, qy, qz]")
    values = [number(v, label) for v in value]
    scale = max(abs(v) for v in values)
    if scale == 0:
        raise ValueError(label + " must be a nonzero quaternion")
    # Scale first to avoid overflow/underflow for non-unit input.
    values = [v / scale for v in values]
    norm = math.sqrt(sum(v * v for v in values))
    return [v / norm for v in values]


def quaternion_from_yaw(yaw):
    yaw = number(yaw, "yaw")
    return [math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)]


def quaternion_yaw(q):
    w, x, y, z = normalized_quaternion(q)
    return wrap(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def endpoint_quaternion(endpoint):
    if "q" in endpoint:
        return normalized_quaternion(endpoint["q"], endpoint["id"] + " q")
    # Legacy node files used yaw, and very old nodes omitted orientation.
    return quaternion_from_yaw(endpoint.get("yaw", 0.))


@dataclass(frozen=True)
class GroundConfig:
    radius: float = 0.6
    body_height: float = 0.5
    max_height_error: float = 0.75
    max_above_source: float = 0.1
    height_weight: float = 1.0


class GroundMap:
    def __init__(self, points, config=GroundConfig()):
        for key in ("radius", "max_height_error", "height_weight"):
            if number(getattr(config, key), key) <= 0:
                raise ValueError(key + " must be positive")
        for key in ("body_height", "max_above_source"):
            if number(getattr(config, key), key) < 0:
                raise ValueError(key + " must be nonnegative")
        values = np.asarray(points, dtype=float)
        if values.ndim != 2 or values.shape[1] != 3:
            raise ValueError("Ground cloud must contain xyz points")
        self.points = values[np.isfinite(values).all(axis=1)].copy()
        if not len(self.points):
            raise ValueError("Ground cloud is empty")
        self.tree = cKDTree(self.points[:, :2])
        self.config = config

    def project(self, source):
        source = np.asarray(position(list(source), "target position"))
        ids = self.tree.query_ball_point(source[:2], self.config.radius)
        if not ids:
            raise ValueError("No ground point within %.3f m of %s" % (self.config.radius, source.tolist()))
        candidates = self.points[ids]
        expected_z = source[2] - self.config.body_height
        error = np.abs(candidates[:, 2] - expected_z)
        valid = ((error <= self.config.max_height_error) &
                 (candidates[:, 2] <= source[2] + self.config.max_above_source))
        if not valid.any():
            raise ValueError("No ground point consistent with target height at " + str(source.tolist()))
        candidates, error = candidates[valid], error[valid]
        score = ((candidates[:, :2] - source[:2]) ** 2).sum(axis=1) + self.config.height_weight * error ** 2
        return candidates[np.argmin(score)].tolist()


@dataclass
class Step:
    kind: str
    label: str
    data: dict

    def to_dict(self):
        return dict(kind=self.kind, label=self.label, **self.data)


def validate_action(action):
    if not isinstance(action, dict) or type(action.get("type")) is not int:
        raise ValueError("Action requires an integer type")
    kind = action["type"]
    if kind == 0:
        number(action.get("yaw"), "rotation yaw")
        if action.get("yaw_ref") not in (0, 1):
            raise ValueError("Invalid rotation yaw_ref")
        if action.get("rot_dir", 0) != 0:
            raise ValueError("DDDMR goal interface supports shortest-angle rotation only")
    elif kind == 1:
        if number(action.get("duration"), "wait duration") <= 0:
            raise ValueError("Wait duration must be positive")
    elif kind == 2:
        if not isinstance(action.get("note", ""), str):
            raise ValueError("Signal note must be a string")
    elif kind == 3:
        ref = action.get("cam_yaw_ref")
        yaw = number(action.get("cam_yaw_deg"), "camera yaw")
        pitch = number(action.get("cam_pitch_deg"), "camera pitch")
        reset = yaw == 361 and pitch == 91
        number(action.get("cam_zoom_ratio", 1.0), "camera zoom")
        if ref not in (0, 1) or (not reset and not -180 <= yaw <= 360):
            raise ValueError("Invalid camera yaw/reference")
        if not reset and not -90 <= pitch <= 90:
            raise ValueError("Invalid camera pitch")
        if type(action.get("need_wait", True)) is not bool:
            raise ValueError("Camera need_wait must be boolean")
        if action.get("rot_dir", 0) != 0:
            raise ValueError("PTZ GOTO interface does not support forced rotation direction")
    else:
        raise ValueError("Unsupported action type " + str(kind))
    for key in ("max_omega", "max_beta"):
        if number(action.get(key, -1), key) > 0:
            raise ValueError("Per-action " + key + " is unsupported by the goal interface")


def camera_target(action, robot_yaw, pan_zero=0.0, pan_sign=1.0, tilt_sign=1.0,
                  default_zoom=1.0):
    """Map task angles to device angles, with matching signs by default."""
    validate_action(action)
    if pan_sign not in (-1, 1) or tilt_sign not in (-1, 1):
        raise ValueError("PTZ calibration signs must be +/-1")
    yaw = action["cam_yaw_deg"]
    if yaw == 361 and action["cam_pitch_deg"] == 91:
        pan, tilt = 0., 0.  # Paired reset command, independent of heading/calibration.
    else:
        relative = yaw if action["cam_yaw_ref"] == 0 else yaw - math.degrees(robot_yaw)
        pan = (math.degrees(wrap(math.radians(relative))) / pan_sign + pan_zero) % 360
        tilt = action["cam_pitch_deg"] / tilt_sign
    zoom = action.get("cam_zoom_ratio", default_zoom)
    if zoom <= 0:
        zoom = default_zoom
    if not 0 <= pan <= 360 or not -90 <= tilt <= 90 or not 1 <= zoom <= 32:
        raise ValueError("Camera target exceeds device pan/tilt/zoom limits")
    return dict(pan=round(pan, 2), tilt=round(tilt, 2), zoom=round(zoom, 1))


def compile_task(task, ground):
    """Expand seqs into ground goals and actions; validate before any execution."""
    if not isinstance(task, dict) or not isinstance(task.get("map_id"), str):
        raise ValueError("Task requires map_id")
    objects, nodes, leaves, edges = {}, {}, {}, {}
    for key, target in (("nodes", nodes), ("leaves", leaves), ("edges", edges)):
        if not isinstance(task.get(key), list):
            raise ValueError("Task requires " + key)
        for value in task[key]:
            if not isinstance(value, dict) or not isinstance(value.get("id"), str) or not value["id"]:
                raise ValueError("Every graph object requires a nonempty id")
            if value["id"] in objects:
                raise ValueError("Duplicate id " + value["id"])
            objects[value["id"]] = value
            target[value["id"]] = value
    endpoints = dict(leaves, **nodes)
    seqs = task.get("seqs")
    if not isinstance(seqs, list) or not seqs:
        raise ValueError("Task requires nonempty seqs")
    steps = []

    def navigation(label, pos, yaw=None, q=None):
        q = normalized_quaternion(q, label + " q") if q is not None else quaternion_from_yaw(yaw)
        steps.append(Step("navigate", label, dict(source_position=position(pos, label),
                     position=ground.project(pos), q=q, yaw=quaternion_yaw(q))))

    def actions(values, label, heading, context=None):
        if not isinstance(values, list):
            raise ValueError(label + " actions must be an array")
        for index, action in enumerate(values):
            validate_action(action)
            # Validate relative/sentinel device targets during preflight as well.
            if action["type"] == 3:
                camera_target(action, 0.0)
            steps.append(Step("action", label + "/" + str(index),
                              dict(action=dict(action), path_yaw=heading,
                                   **(dict(context, sub_task_final=index == len(values) - 1)
                                      if context is not None else {}))))

    def resolved_edge(edge):
        if edge.get("type") != 0:
            raise ValueError("Only type=0 DDDMR path edges are supported: " + edge["id"])
        direction = edge.get("dir_mask")
        if direction not in (1, 2):
            raise ValueError("Execution needs a resolved edge direction (1 or 2)")
        if edge.get("yaw_ref", 0) not in (0, 1) or edge.get("rot_dir", 0) != 0:
            raise ValueError("Unsupported path heading/rotation mode")
        for key in ("max_vel", "max_acc", "max_omega", "max_beta"):
            if number(edge.get(key, -1), key) > 0:
                raise ValueError("Per-edge " + key + " cannot be enforced by the DDDMR action; configure navigation limits")
        wps = edge.get("wps")
        if not isinstance(wps, list) or len(wps) < 2:
            raise ValueError("Generated path edge needs at least two waypoints")
        points = [position(p, edge["id"] + " waypoint") for p in wps]
        source, target = edge.get("n1"), edge.get("n2")
        if direction == 2:
            source, target, points = target, source, list(reversed(points))
        # Generated leaf waypoints have an inherited UAV take_off_height offset.
        # Use recorded endpoint positions; every target is projected to ground.
        if source in endpoints:
            points[0] = position(endpoints[source].get("pos"), source)
        if target in endpoints:
            points[-1] = position(endpoints[target].get("pos"), target)
        return source, target, points

    previous_endpoint = None
    incoming_path_yaw = None
    inspected_nodes = set()
    for index, seq in enumerate(seqs):
        if not isinstance(seq, dict) or type(seq.get("type")) is not int:
            raise ValueError("Invalid seq")
        sid, kind = seq.get("id"), seq["type"]
        if kind in (0, 1):
            table = leaves if kind == 0 else nodes
            if sid not in table:
                raise ValueError("Seq references missing endpoint " + str(sid))
            if previous_endpoint is not None and previous_endpoint != sid:
                raise ValueError("Disconnected seq endpoint " + sid)
            endpoint = table[sid]
            q = endpoint_quaternion(endpoint)
            yaw = quaternion_yaw(q)
            navigation(sid, endpoint.get("pos"), q=q)
            if kind == 1 and not (task.get('task_seq_type') == 'node' and sid in inspected_nodes):
                sub_tasks = endpoint.get("sub_tasks", [])
                if not isinstance(sub_tasks, list):
                    raise ValueError("Node sub_tasks must be an array")
                for sub in sub_tasks:
                    if not isinstance(sub, dict) or not isinstance(sub.get("id"), str):
                        raise ValueError("Invalid sub-task")
                    actions(sub.get("actions"), sid + "/" + sub["id"],
                            incoming_path_yaw if incoming_path_yaw is not None else yaw,
                            dict(node_id=sid, sub_task_id=sub['id'],
                                 point=copy.deepcopy(endpoint), sub_task=copy.deepcopy(sub)))
                # No sub-tasks: arrival completes the point. Otherwise its final
                # action completes the point only after every sub-task succeeds.
                steps[-1].data.update(node_id=sid, node_final=True)
                inspected_nodes.add(sid)
            previous_endpoint = sid
        elif kind == 2:
            if sid not in edges:
                raise ValueError("Seq references missing edge " + str(sid))
            edge = edges[sid]
            source, target, points = resolved_edge(edge)
            incoming_path_yaw = math.atan2(points[-1][1] - points[-2][1],
                                          points[-1][0] - points[-2][0])
            if previous_endpoint is not None and previous_endpoint != source:
                raise ValueError("Disconnected edge " + sid)
            path_yaw = math.atan2(points[1][1] - points[0][1], points[1][0] - points[0][0])
            actions(edge.get("n1_pre_actions" if edge["dir_mask"] == 1 else "n2_pre_actions", []),
                    sid + "/departure", path_yaw)
            next_seq = seqs[index + 1] if index + 1 < len(seqs) else {}
            next_is_target = next_seq.get("type") in (0, 1) and next_seq.get("id") == target
            for wi, point in enumerate(points):
                if wi == 0 and previous_endpoint == source:
                    continue
                if wi == len(points) - 1 and next_is_target:
                    continue  # endpoint seq will navigate with its recorded body yaw
                other = points[wi + 1] if wi + 1 < len(points) else points[wi - 1]
                dx, dy = other[0] - point[0], other[1] - point[1]
                if wi == len(points) - 1:
                    dx, dy = -dx, -dy
                yaw = edge.get("yaw", 0.0) if edge.get("yaw_ref", 0) == 1 else math.atan2(dy, dx)
                navigation(sid + "/wp_" + str(wi), point, yaw)
            previous_endpoint = target
        else:
            raise ValueError("Unknown seq type " + str(kind))
    if seqs[-1]["type"] != 0:
        raise ValueError("Task must finish at a leaf endpoint")
    return steps
