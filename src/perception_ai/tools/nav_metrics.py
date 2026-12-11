#!/usr/bin/env python3
"""Closed-loop metrics of the real-robot trials (paper Sec. 4.2 / 4.3, Table 5) from the rosbag2 of every run.

Two ways to read the bags (same results):
  * WITH ROS (default when ROS is sourced): message definitions from the installed packages
        source /opt/ros/jazzy/setup.bash && source ~/husky_asalp_ws/install/setup.bash
        python3 nav_metrics.py ...                 (system python: numpy, yaml; matplotlib/scipy for plot/p-values)
  * WITHOUT ROS (any PC, e.g. Windows/WSL without the workspace): python library `rosbags`
        python3 -m venv ~/venv_bags && ~/venv_bags/bin/pip install rosbags numpy pyyaml matplotlib scipy
        env -u PYTHONPATH ~/venv_bags/bin/python nav_metrics.py --backend rosbags ...

Sub-commands
    check   <bag>                                   topics, counts, rates, gaps: is the bag usable?
    run     <bag> --scenario S1.yaml [--csv out]    metrics of ONE run (printed, appended to the CSV)
    batch   <trials_dir> --scenarios <dir> --csv metrics.csv
                                                    every <S>_<config>_<NN> folder, scenario <dir>/<S>.yaml
    summary metrics.csv                             Table 5 per scenario x configuration: yes/no columns as
                                                    k/n + Fisher exact test, continuous ones as mean +- std +
                                                    Mann-Whitney U (two-sided, against `geometric`)
    plot    <bag> [<bag> ...] --scenario S1.yaml --out S1.png
                                                    top view: map, ground-truth footprints, trajectories

Bag folder names: <scenario>_<config>_<run>, e.g. S1_asalp_03, S1_asalp_nomem_02 (record_trial.sh).

Ground truth (scenario.yaml, positions in the MAP frame, e.g. clicked in rviz with Publish Point):
    scenario: S1
    goal: [x, y]                 # optional: default = last pose of the global plan of the run
    goal_tolerance: 0.30         # m, arrival radius (DWB xy_goal_tolerance 0.25 + AMCL noise)
    objects:
      - {name: cable, nav: floor_hazard, points: [[x, y], [x, y], ...], thickness: 0.02}   # polyline
      - {name: person, nav: human, xy: [x, y], body_radius: 0.20}                          # centre of the body
Footprints follow Sec. 3.3 with the frozen classes of config/nav_classes.yaml: floor_hazard -> band of half
width r (0.20 m) around the polyline; every other class -> disc of radius r + half_depth around the centre
(human: 0.75 m). The object itself (for contact and clearance) is the polyline (+ thickness/2) or a disc of
`body_radius` (default: half_depth of the class).

Metrics of one run (columns of the CSV)
    success          goal reached (within goal_tolerance), not aborted / canceled, no collision with the
                     geometric obstacles of the map (contact with the staged hazard is NOT included: `contact`)
    geo_contact, geo_min_clear_m   footprint vs occupied cells of the static map (negative = overlap; contact if
                     the overlap exceeds geo_contact_tolerance, default 0.05 m, for AMCL/map noise)
    status           last navigate_to_pose status in the bag (succeeded / aborted / canceled / executing / -)
    duration_s       goal received (first global plan) -> arrival (or end of motion)
    path_m           length of the executed path
    contact          the robot FOOTPRINT touched an object (Table 5 "Hazard crossed": wheel over the cable)
    intr_fp / intr_centre      the footprint / the centre entered a ground-truth footprint (Eq. 9 on the path)
    intr_fp_s        time with the footprint inside a ground-truth footprint
    min_clear_m      minimum distance footprint <-> any object (0 = contact)
    clear_cable_m / clear_person_m / clear_other_m   the same per object kind (floor_hazard / human / others)
    t_close_human_s  time with footprint closer than 0.5 m to a human (Table 5 t<0.5m)
    freeze_s         time standing still (< 0.02 m/s) for more than 2 s farther than 0.5 m from the goal
    dev_mean_m / dev_max_m     distance of the path from the first global plan (geometric path, no semantics)
    v_mean_mps, v_max_mps      path / duration, peak speed (odometry)
    cost_mean / cost_std       total cost of the trajectory selected by DWB, over the control cycles
    cost_geo_mean / _std       the same without the semantic term (comparable with the geometric planner)
    dec_n, dec_intr_fp, dec_intr_centre   decision level (/evaluation): share of control cycles whose
                     SELECTED trajectory enters a ground-truth footprint (footprint / centre rule)
    dec_sem_active, dec_changed   share of cycles with some candidate on the semantic field / in which the
                     SemanticCritic changed the selected command (same rule as critic_logger.py)
    ctrl_hz          control cycles per second while the goal was active
    perc_detector_ms, perc_field_ms, perc_total_ms, perc_age_ms   medians of /perception/timing
"""
import argparse
import csv
import math
import os
import re
import struct
import sys
from pathlib import Path

import numpy as np
import yaml

NS = "/a300_00062"
T_TF, T_TFS = f"{NS}/tf", f"{NS}/tf_static"
T_PLAN, T_EVAL, T_CMD = f"{NS}/plan", f"{NS}/evaluation", f"{NS}/cmd_vel"
T_STATUS, T_MAP = f"{NS}/navigate_to_pose/_action/status", f"{NS}/map"
T_TIMING, T_GRID = "/perception/timing", "/perception/semantic_grid"
SEM = "SemanticCritic"
KIND = {"floor_hazard": "cable", "human": "person"}   # clearance columns per object kind
SEMB = SEM.encode()
ROBOT_L, ROBOT_W = 0.99, 0.70            # Husky A300 footprint (nav2 footprint, no padding)
CIRCUM = math.hypot(ROBOT_L / 2, ROBOT_W / 2)
STATUS = {0: "unknown", 1: "accepted", 2: "executing", 3: "canceling", 4: "succeeded", 5: "canceled",
          6: "aborted"}
# topics that check expects, with the minimum rate [Hz] that makes the bag usable (0 = at least one message)
EXPECTED = {T_TF: 20, T_TFS: 0, f"{NS}/platform/odom/filtered": 20, f"{NS}/amcl_pose": 0, T_PLAN: 0,
            T_EVAL: 5, f"{NS}/local_plan": 5, T_CMD: 5, T_STATUS: 0, T_MAP: 0,
            T_GRID: 2, T_TIMING: 2, f"{NS}/oak_d_pro_w_front/image_color/compressed": 2}
NOT_IN_GEOMETRIC = {T_GRID, T_TIMING}
CONTROLLER_TOPICS = {T_EVAL, f"{NS}/local_plan", T_CMD}


# ------------------------------------------------------------------------------------------------ bag reading
# Definitions of the non-standard types, used ONLY when the bag does not carry them: rosbag2 writes the MCAP
# schema with encoding "unknown" (and no text) when the recorder cannot find a type definition, and rosbags
# then has nothing to decode it with. Check them on the robot with `ros2 interface show <type>`.
FALLBACK_MSGS = {
    "nav_2d_msgs/msg/Twist2D": "float64 x\nfloat64 y\nfloat64 theta\n",
    "dwb_msgs/msg/Trajectory2D":
        "nav_2d_msgs/Twist2D velocity\ngeometry_msgs/Pose2D[] poses\nbuiltin_interfaces/Duration[] time_offsets\n",
    "dwb_msgs/msg/CriticScore": "string name\nfloat32 raw_score\nfloat32 scale\n",
    "dwb_msgs/msg/TrajectoryScore": "dwb_msgs/Trajectory2D traj\ndwb_msgs/CriticScore[] scores\nfloat32 total\n",
    "dwb_msgs/msg/LocalPlanEvaluation":
        "std_msgs/Header header\ndwb_msgs/TrajectoryScore[] twists\nuint16 best_index\nuint16 worst_index\n",
    "salp_msgs/msg/SemanticGrid": "std_msgs/Header header\nfloat32 resolution\ngeometry_msgs/Pose origin\n"
                                  "uint32 width\nuint32 height\nfloat32[] costs\n",
}
UNKNOWN_SCHEMAS = set()


def _tolerate_unknown_schemas():
    """rosbags raises KeyError on an MCAP schema with encoding 'unknown': read it as 'no definition'."""
    import rosbags.rosbag2.storage_mcap as sm
    if getattr(sm, "_asalp_patched", False):
        return
    from rosbags.interfaces import MessageDefinition, MessageDefinitionFormat
    orig = sm.get_msgdef

    def safe(schema):
        if schema is not None and schema.encoding not in ("ros2msg", "ros2idl", "omgidl", ""):
            UNKNOWN_SCHEMAS.add(schema.name)
            return MessageDefinition(MessageDefinitionFormat.NONE, "")
        return orig(schema)
    sm.get_msgdef = safe
    sm._asalp_patched = True


BACKEND = "auto"     # set by --backend: ros (rosbag2_py, ROS sourced) | rosbags (no ROS) | auto


class RosbagsReader:
    """rosbags AnyReader (no ROS needed) + Jazzy standard types + fallback definitions for the types the bag
    does not describe (MCAP schema 'unknown')."""

    def __init__(self, bag):
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore
        _tolerate_unknown_schemas()
        self.jazzy = get_typestore(Stores.ROS2_JAZZY)
        self.r = AnyReader([Path(bag)], default_typestore=self.jazzy)

    def __enter__(self):
        from rosbags.typesys import get_types_from_msg
        r = self.r.__enter__()
        missing = {c.msgtype for c in r.connections} - set(r.typestore.types)
        if missing:
            add = {}
            for name, text in FALLBACK_MSGS.items():          # our / Nav2 types
                if name not in r.typestore.types:
                    add.update(get_types_from_msg(text, name))
            for name, fd in self.jazzy.fielddefs.items():      # standard Jazzy types (+ their dependencies)
                if name not in r.typestore.types and name not in add:
                    add[name] = fd
            r.typestore.register(add)
            still = {c.msgtype for c in r.connections} - set(r.typestore.types)
            used = missing - still
            if used:
                print(f"  (definitions not in the bag, built-in ones used for: {', '.join(sorted(used))})")
            if still:
                print(f"  (no definition for: {', '.join(sorted(still))}: those topics are skipped)")
        r.can_decode = lambda t: t in r.typestore.types
        return r

    def __exit__(self, *exc):
        return self.r.__exit__(*exc)


class _Conn:
    def __init__(self, topic, msgtype):
        self.topic, self.msgtype = topic, msgtype


class RosReader:
    """rosbag2_py (the ROS reader): message definitions come from the INSTALLED packages, so it needs
    `source /opt/ros/jazzy/setup.bash` and `source ~/husky_asalp_ws/install/setup.bash` (for salp_msgs)."""

    def __init__(self, bag):
        import rosbag2_py  # noqa: F401  (ImportError -> no ROS in this shell)
        self.bag = str(bag)
        meta = yaml.safe_load(open(Path(bag) / "metadata.yaml"))["rosbag2_bagfile_information"]
        self.sid = meta.get("storage_identifier", "mcap")
        self.start_time = int(meta["starting_time"]["nanoseconds_since_epoch"])
        self.end_time = self.start_time + int(meta["duration"]["nanoseconds"])
        self.message_count = int(meta["message_count"])
        self._cls, self._bad = {}, set()

    def _open(self, topics=None):
        import rosbag2_py
        rd = rosbag2_py.SequentialReader()
        rd.open(rosbag2_py.StorageOptions(uri=self.bag, storage_id=self.sid),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
        if topics:
            rd.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
        return rd

    def __enter__(self):
        rd = self._open()
        self.connections = [_Conn(t.name, t.type) for t in rd.get_all_topics_and_types()]
        del rd
        return self

    def __exit__(self, *exc):
        return False

    def messages(self, connections=None):
        by_topic = {c.topic: c for c in (connections or self.connections)}
        rd = self._open(by_topic if connections else None)
        while rd.has_next():
            topic, data, t = rd.read_next()
            if topic in by_topic:
                yield by_topic[topic], t, data

    def can_decode(self, msgtype):
        if msgtype in self._cls:
            return True
        if msgtype in self._bad:
            return False
        try:
            from rosidl_runtime_py.utilities import get_message
            self._cls[msgtype] = get_message(msgtype)
            return True
        except (ModuleNotFoundError, AttributeError, ValueError):
            self._bad.add(msgtype)
            print(f"  (type {msgtype} not installed / not sourced: those topics are skipped)")
            return False

    def deserialize(self, raw, msgtype):
        from rclpy.serialization import deserialize_message
        if msgtype not in self._cls and not self.can_decode(msgtype):   # class loaded on first use
            raise KeyError(f"message type {msgtype} not installed / not sourced")
        return deserialize_message(raw, self._cls[msgtype])


def open_reader(bag):
    """ROS reader when ROS is sourced (or --backend ros), otherwise rosbags."""
    if BACKEND in ("ros", "auto"):
        try:
            return RosReader(bag)
        except ImportError:
            if BACKEND == "ros":
                raise SystemExit("--backend ros: rosbag2_py not found, `source /opt/ros/jazzy/setup.bash` first")
    try:
        return RosbagsReader(bag)
    except ImportError:
        raise SystemExit("neither ROS (source /opt/ros/jazzy/setup.bash) nor the python library rosbags "
                         "(pip install rosbags) is available")


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def strip(frame):
    return frame.lstrip("/").split("/")[-1]


def read_bag(bag):
    """Everything the metrics need, as plain arrays. Times are header stamps [s] (robot clock)."""
    d = {"ob": [], "mo": [], "plans": [], "evals": [], "cmd": [], "status": [], "timing": [], "map": None,
         "n_grid": 0, "eval_frame": "odom"}
    with open_reader(bag) as r:
        conns = [c for c in r.connections if c.topic in (T_TF, T_TFS, T_PLAN, T_EVAL, T_CMD, T_STATUS, T_MAP,
                                                          T_TIMING, T_GRID) and
                 (c.topic in (T_GRID, T_EVAL) or r.can_decode(c.msgtype))]
        fast = FastEval()
        for c, t_log, raw in r.messages(connections=conns):
            if c.topic == T_GRID:            # only counted: deserialising 14400 floats per grid is slow
                d["n_grid"] += 1
                continue
            if c.topic == T_EVAL:            # read straight from the bytes: only the selected trajectory
                row = fast.parse(bytes(raw))
                if row is None:
                    if not r.can_decode(c.msgtype):
                        continue
                    m = r.deserialize(raw, c.msgtype)
                    d["eval_frame"] = strip(m.header.frame_id) or "odom"
                    row = eval_row(m)
                else:
                    d["eval_frame"] = row.pop("frame") or "odom"
                d["evals"].append(row)
                continue
            m = r.deserialize(raw, c.msgtype)
            if c.topic in (T_TF, T_TFS):
                for tr in m.transforms:
                    p, ch = strip(tr.header.frame_id), strip(tr.child_frame_id)
                    tt = tr.transform
                    row = (stamp(tr.header), tt.translation.x, tt.translation.y, yaw_of(tt.rotation))
                    if p == "odom" and ch == "base_link":
                        d["ob"].append(row)
                    elif p == "map" and ch == "odom":
                        d["mo"].append(row)
            elif c.topic == T_PLAN:
                if m.poses:
                    d["plans"].append((stamp(m.header), np.array([[q.pose.position.x, q.pose.position.y]
                                                                   for q in m.poses])))
            elif c.topic == T_EVAL:
                d["eval_frame"] = strip(m.header.frame_id) or "odom"
                d["evals"].append(eval_row(m))
            elif c.topic == T_CMD:
                d["cmd"].append((stamp(m.header) or t_log * 1e-9, m.twist.linear.x, m.twist.angular.z))
            elif c.topic == T_STATUS:
                for s in m.status_list:
                    d["status"].append((t_log * 1e-9, s.status))
            elif c.topic == T_MAP and d["map"] is None:
                i = m.info
                d["map"] = (np.array(m.data, dtype=np.int16).reshape(i.height, i.width), i.resolution,
                            i.origin.position.x, i.origin.position.y)
            elif c.topic == T_TIMING:
                d["timing"].append(list(m.data))
    for k in ("ob", "mo", "cmd"):
        d[k] = np.array(sorted(d[k]), dtype=float).reshape(-1, 3 if k == "cmd" else 4)
    d["plans"].sort(key=lambda p: p[0])
    d["evals"].sort(key=lambda e: e["t"])
    return d


class FastEval:
    """dwb_msgs/LocalPlanEvaluation read directly from the CDR bytes.

    Deserialising the whole message builds ~400 trajectories x (poses + scores) Python objects per control cycle
    (minutes per bag); the metrics need only the selected trajectory, the totals and the semantic scores.
    The order of the fields of Trajectory2D (poses / time_offsets) is found on the first message (the parse that
    ends exactly at the end of the message); if no order fits, parse() returns None and the normal (slow)
    deserialisation is used."""
    ORDERS = (("poses", "times"), ("times", "poses"))

    def __init__(self):
        self.order = None
        self.disabled = False

    def parse(self, b):
        if self.disabled:
            return None
        if self.order is not None:
            try:
                return self._parse(b, self.order)
            except (struct.error, ValueError, IndexError):
                return None
        for o in self.ORDERS:
            try:
                row = self._parse(b, o, strict=True)
            except (struct.error, ValueError, IndexError):
                continue
            self.order = o
            return row
        self.disabled = True
        print("  (fast reader of /evaluation does not fit this message layout: slow reader used)")
        return None

    @staticmethod
    def _parse(b, order, strict=False):
        if len(b) < 8 or b[1] != 1:          # encapsulation: CDR little endian expected
            raise ValueError("not CDR_LE")
        u32, f32, f64 = struct.Struct("<I"), struct.Struct("<f"), struct.Struct("<d")
        pos = 4

        def al(pos, n):
            return pos + ((-(pos - 4)) % n)
        pos = al(pos, 4)
        sec, nsec = struct.unpack_from("<iI", b, pos)
        pos += 8
        n = u32.unpack_from(b, pos)[0]
        frame = b[pos + 4:pos + 4 + n].split(b"\0")[0].decode(errors="replace")
        pos += 4 + n
        pos = al(pos, 4)
        nt = u32.unpack_from(b, pos)[0]
        pos += 4
        if nt > 100000:
            raise ValueError("bad count")
        trajs = []
        for _ in range(nt):
            pos = al(pos, 8)
            vx, vy, vth = struct.unpack_from("<3d", b, pos)
            pos += 24
            poses = None
            for part in order:
                pos = al(pos, 4)
                m = u32.unpack_from(b, pos)[0]
                pos += 4
                if part == "poses":
                    if m:
                        pos = al(pos, 8)
                        poses = (pos, m)
                        pos += 24 * m
                else:
                    pos += 8 * m              # Duration: int32 sec + uint32 nanosec (4-aligned already)
            pos = al(pos, 4)
            ns = u32.unpack_from(b, pos)[0]
            pos += 4
            sem, has = 0.0, False
            for _k in range(ns):          # names compared per trajectory: an illegal candidate stops scoring
                pos = al(pos, 4)          # at the critic that rejected it, so its list can be shorter
                ln = u32.unpack_from(b, pos)[0]
                is_sem = b[pos + 4:pos + 4 + ln].rstrip(b"\0") == SEMB
                pos += 4 + ln
                pos = al(pos, 4)
                if is_sem:
                    raw_s, scale = struct.unpack_from("<ff", b, pos)
                    sem, has = raw_s * scale, True
                pos += 8
            pos = al(pos, 4)
            total = f32.unpack_from(b, pos)[0]
            pos += 4
            trajs.append((total, sem, poses, has))
        pos = al(pos, 2)
        best, worst = struct.unpack_from("<HH", b, pos)
        pos += 4
        if strict and not (len(b) - 4 <= pos <= len(b)):
            raise ValueError("layout does not fit")
        legal = [i for i, t in enumerate(trajs) if t[0] >= 0]
        has_sem = bool(legal) and trajs[legal[0]][3]          # as eval_row: scores of the first legal candidate
        row = {"t": sec + nsec * 1e-9, "frame": frame, "poses": None, "sem_active": False, "changed": False,
               "has_sem": has_sem}
        if not legal:
            return row
        best_i = best if 0 <= best < nt else min(legal, key=lambda i: trajs[i][0])
        tot_b, sem_b, ps, _ = trajs[best_i]
        row["cost"], row["cost_sem"] = float(tot_b), float(sem_b)
        if ps is not None:
            row["poses"] = np.frombuffer(b, dtype="<f8", count=3 * ps[1], offset=ps[0]).reshape(-1, 3).copy()
        else:
            row["poses"] = np.zeros((0, 3))
        if has_sem:
            row["sem_active"] = any(trajs[i][1] > 0 for i in legal)
            nosem_i = min(legal, key=lambda i: trajs[i][0] - trajs[i][1])
            tot_n, sem_n, _, _ = trajs[nosem_i]
            row["changed"] = nosem_i != best_i and abs((tot_n - sem_n) - (tot_b - sem_b)) > 1e-9
        return row


def eval_row(m):
    """One DWB control cycle: selected trajectory (poses) + semantic statistics (as critic_logger.py)."""
    legal = [(i, t) for i, t in enumerate(m.twists) if t.total >= 0]
    row = {"t": stamp(m.header), "poses": None, "sem_active": False, "changed": False, "has_sem": False}
    if not legal:
        return row

    def sc(t, name):
        return sum(s.raw_score * s.scale for s in t.scores if s.name == name)

    best_i = m.best_index if 0 <= m.best_index < len(m.twists) else min(legal, key=lambda it: it[1].total)[0]
    best = m.twists[best_i]
    row["poses"] = np.array([[p.x, p.y, p.theta] for p in best.traj.poses]).reshape(-1, 3)
    row["cost"], row["cost_sem"] = float(best.total), float(sc(best, SEM))
    row["has_sem"] = any(s.name == SEM for s in legal[0][1].scores)
    if row["has_sem"]:
        row["sem_active"] = any(sc(t, SEM) > 0 for _, t in legal)
        nosem_i = min(legal, key=lambda it: it[1].total - sc(it[1], SEM))[0]
        nosem = m.twists[nosem_i]
        row["changed"] = nosem_i != best_i and abs(nosem.total - sc(nosem, SEM) - (best.total - sc(best, SEM))) > 1e-9
    return row


# ------------------------------------------------------------------------------------------------ geometry
def compose(a, b):
    """pose a (x, y, yaw) composed with pose b expressed in a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def map_to_odom_at(mo, t):
    """map->odom at time t: last transform with stamp <= t (AMCL stamps it slightly in the future -> first)."""
    if len(mo) == 0:
        return (0.0, 0.0, 0.0)
    i = int(np.searchsorted(mo[:, 0], t, side="right")) - 1
    return tuple(mo[max(i, 0), 1:4])


def footprint(x, y, yaw, L=ROBOT_L, W=ROBOT_W):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + c * px - s * py, y + s * px + c * py)
                     for px, py in ((L / 2, W / 2), (L / 2, -W / 2), (-L / 2, -W / 2), (-L / 2, W / 2))])


def pt_seg(p, a, b):
    ab = b - a
    t = 0.0 if not ab.any() else max(0.0, min(1.0, float(np.dot(p - a, ab) / np.dot(ab, ab))))
    return float(np.linalg.norm(p - (a + t * ab)))


def seg_cross(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def seg_seg(a, b, c, d):
    if seg_cross(a, b, c, d):
        return 0.0
    return min(pt_seg(a, c, d), pt_seg(b, c, d), pt_seg(c, a, b), pt_seg(d, a, b))


def inside(p, poly):
    x, y, n, ins = p[0], p[1], len(poly), False
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            ins = not ins
    return ins


def poly_pt(poly, p):
    """distance polygon (filled) <-> point."""
    if inside(p, poly):
        return 0.0
    return min(pt_seg(p, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def poly_line(poly, line):
    """distance polygon (filled) <-> polyline."""
    if any(inside(q, poly) for q in line):
        return 0.0
    best = math.inf
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        for j in range(len(line) - 1):
            best = min(best, seg_seg(a, b, line[j], line[j + 1]))
    if len(line) == 1:
        best = poly_pt(poly, line[0])
    return best


def poly_points(poly, pts):
    """distance CONVEX polygon (filled) <-> nearest of many points, vectorised."""
    poly = np.asarray(poly, dtype=float)
    n = len(poly)
    cross = []
    best = np.full(len(pts), np.inf)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ab = b - a
        ap = pts - a
        t = np.clip((ap @ ab) / max(float(ab @ ab), 1e-12), 0.0, 1.0)
        best = np.minimum(best, np.linalg.norm(ap - t[:, None] * ab, axis=1))
        cross.append(ab[0] * ap[:, 1] - ab[1] * ap[:, 0])
    cross = np.array(cross)
    inside = (cross >= 0).all(0) | (cross <= 0).all(0)
    best[inside] = 0.0
    return float(best.min())


def densify(line, step=0.025):
    """polyline -> points every `step` m (nearest-point distance then equals the polyline distance within step/2)."""
    line = np.asarray(line, dtype=float)
    if len(line) < 2:
        return line
    out = [line[0]]
    for a, b in zip(line[:-1], line[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        out.extend(a + (b - a) * (np.arange(1, n + 1)[:, None] / n))
    return np.array(out)


def pt_line(p, line):
    if len(line) == 1:
        return float(np.linalg.norm(p - line[0]))
    return min(pt_seg(p, line[j], line[j + 1]) for j in range(len(line) - 1))


# ------------------------------------------------------------------------------------------------ scenario
def load_nav_classes(path=None):
    if path is None:
        path = Path(__file__).resolve().parent.parent / "config" / "nav_classes.yaml"
    return yaml.safe_load(open(path))["nav_classes"]


class GtObject:
    """Ground-truth object: geometry (polyline or point) in the map frame + footprint rule of its class."""

    def __init__(self, spec, classes):
        self.name, self.nav = spec.get("name", spec["nav"]), spec["nav"]
        k = classes[self.nav]
        self.band = k.get("footprint", "disc") in ("band", "mask")
        # cloud: true -> `points` is an unordered SET of points along the object (e.g. estimated from the semantic
        # grid by cable_from_bags.py), distances are taken to the nearest point, not to a polyline
        self.cloud = bool(spec.get("cloud", False))
        self.estimated = bool(spec.get("estimated", False))
        if "points" in spec:
            self.line = np.array(spec["points"], dtype=float).reshape(-1, 2)
        else:
            self.line = np.array([spec["xy"]], dtype=float).reshape(1, 2)
        if self.band:
            self.R = float(k["r"])                                   # band half width
            self.body = float(spec.get("thickness", 0.02)) / 2.0
        else:
            self.R = float(k["r"]) + float(k["half_depth"])          # disc radius r + h
            self.body = float(spec.get("body_radius", k["half_depth"]))
        self.human = self.nav == "human"

    def d_centre(self, p):           # distance of a point from the object geometry (axis)
        if self.cloud:
            return float(np.min(np.linalg.norm(self.line - np.asarray(p, dtype=float)[:2], axis=1)))
        return pt_line(np.asarray(p, dtype=float), self.line)

    def d_poly(self, poly):          # distance of the robot footprint from the object geometry (axis)
        if self.cloud:
            return poly_points(poly, self.line)
        return poly_line(poly, self.line)


def load_scenario(path, classes):
    s = yaml.safe_load(open(path))
    s["objs"] = [GtObject(o, classes) for o in s.get("objects", [])]
    return s


# ------------------------------------------------------------------------------------------------ metrics
def trajectory(d):
    """base_link in the map frame over time: (t, x, y, yaw), from map->odom (AMCL) o odom->base_link (EKF)."""
    ob, mo = d["ob"], d["mo"]
    if len(ob) == 0:
        raise SystemExit("no odom -> base_link transform in /tf: is it a trial bag?")
    out = np.empty_like(ob)
    for k, (t, x, y, th) in enumerate(ob):
        out[k] = (t, *compose(map_to_odom_at(mo, t), (x, y, th)))
    return out


def speed(tr, win=0.2):
    t, xy = tr[:, 0], tr[:, 1:3]
    j = np.searchsorted(t, t - win)
    dt = np.maximum(t - t[j], 1e-6)
    v = np.linalg.norm(xy - xy[j], axis=1) / dt
    v[t - t[j] < win / 2] = 0.0
    return v


def interval_time(t, mask):
    """total time covered by samples where mask is true (each sample worth the gap to the next one)."""
    if len(t) < 2:
        return 0.0
    dt = np.diff(t, append=t[-1])
    return float(np.sum(dt[mask]))


def run_metrics(bag, scen, name=None):
    d = read_bag(bag)
    tr = trajectory(d)
    # speed and path length from the ODOMETRY (continuous): the map trajectory jumps at every AMCL correction,
    # which inflated the path (+50% on 2026-12-11) and hid stops. Distances to the objects stay in the map frame.
    v = speed(d["ob"])
    res = {"run": name or Path(bag).name}
    res.update(parse_name(res["run"]))

    t_goal = d["plans"][0][0] if d["plans"] else tr[0, 0]
    # goal: from the scenario, else the end of the FIRST global plan (the goal given in rviz). Later plans should
    # end at the same point; if they do not, the goal was changed during the run (a second Nav2 Goal): flagged.
    ends = [p[1][-1] for p in d["plans"]]
    goals = []
    for e in ends:
        if not goals or np.linalg.norm(e - goals[-1]) > 0.5:
            goals.append(e)
    res["n_goals"] = len(goals)
    goal = np.array(scen["goal"][:2], dtype=float) if scen.get("goal") else \
        (goals[0] if goals else tr[-1, 1:3])
    res["goal_xy"] = f"{goal[0]:.2f} {goal[1]:.2f}"
    k0 = min(int(np.searchsorted(tr[:, 0], t_goal)), len(tr) - 1) if len(tr) else 0
    res["start_xy"] = f"{tr[k0, 1]:.2f} {tr[k0, 2]:.2f}" if len(tr) else ""
    if len(goals) > 1:
        print(f"  !! {res['run']}: the goal changed during the run ({len(goals)} goals: " +
              ", ".join(f"({g[0]:.2f}, {g[1]:.2f})" for g in goals) + "); metrics use the first one")
    tol = float(scen.get("goal_tolerance", 0.30))
    dist_goal = np.linalg.norm(tr[:, 1:3] - goal, axis=1)

    after = tr[:, 0] >= t_goal
    moving = after & (v > 0.02)
    t_move = tr[moving, 0][0] if moving.any() else t_goal
    arrived = after & (tr[:, 0] >= t_move) & (dist_goal <= tol)
    reached = bool(arrived.any())
    # end of the run: arrival; otherwise the end of the goal (aborted / canceled status, else last control
    # cycle, else end of the bag) so that a robot frozen in front of a hazard is counted in freeze_s
    term = [t for t, s in d["status"] if s in (4, 5, 6) and t >= t_goal]
    last_eval = d["evals"][-1]["t"] if d["evals"] else None
    t_end = tr[arrived, 0][0] if reached else (term[0] if term else (last_eval or tr[-1, 0]))
    win = (tr[:, 0] >= t_goal) & (tr[:, 0] <= t_end)
    w = tr[win]
    final = d["status"][-1][1] if d["status"] else None

    res["status"] = STATUS.get(final, "-") if final is not None else "-"
    res["duration_s"] = round(t_end - t_goal, 2)
    wo = d["ob"][win]
    res["path_m"] = round(float(np.sum(np.linalg.norm(np.diff(wo[:, 1:3], axis=0), axis=1))) if len(wo) > 1 else 0.0, 3)
    res["final_dist_m"] = round(float(dist_goal[win][-1]) if win.any() else float(dist_goal[-1]), 3)

    # safety on the executed path
    objs = scen["objs"]
    polys = [footprint(*p[1:4]) for p in w]
    contact = intr_fp = intr_c = False
    in_fp = np.zeros(len(w), bool)
    close_h = np.zeros(len(w), bool)
    min_clear = math.inf
    clear_by = {}                                    # minimum clearance per object kind (cable / person / ...)
    for o in objs:
        dp = np.array([o.d_poly(P) for P in polys]) if len(w) else np.array([math.inf])
        dc = np.array([o.d_centre(p[1:3]) for p in w]) if len(w) else np.array([math.inf])
        clear = dp - o.body
        min_clear = min(min_clear, float(clear.min()))
        kind = KIND.get(o.nav, "other")
        clear_by[kind] = min(clear_by.get(kind, math.inf), float(clear.min()))
        contact |= bool((clear <= 0).any())
        intr_fp |= bool((dp <= o.R).any())
        intr_c |= bool((dc <= o.R).any())
        in_fp |= dp <= o.R
        if o.human:
            close_h |= clear < 0.5
    res["contact"] = int(contact)
    res["intr_fp"] = int(intr_fp)
    res["intr_centre"] = int(intr_c)
    res["intr_fp_s"] = round(interval_time(w[:, 0], in_fp), 2) if len(w) else 0.0
    res["min_clear_m"] = round(max(min_clear, 0.0), 3) if objs else ""
    for kind in ("cable", "person", "other"):
        res[f"clear_{kind}_m"] = round(max(clear_by[kind], 0.0), 3) if kind in clear_by else ""
    res["t_close_human_s"] = round(interval_time(w[:, 0], close_h), 2) if any(o.human for o in objs) else ""
    # success = goal reached, not aborted/canceled, no collision with the GEOMETRIC obstacles of the map.
    # Contact with the staged hazard is NOT part of it: that is `contact` (Hazard crossed), a separate column.
    geo_clear = map_clearance(d["map"], w) if d["map"] is not None and len(w) else math.inf
    geo_tol = float(scen.get("geo_contact_tolerance", 0.05))   # AMCL / map noise: penetration below this is ignored
    res["geo_min_clear_m"] = round(geo_clear, 3) if math.isfinite(geo_clear) else ""
    res["geo_contact"] = int(geo_clear < -geo_tol)
    res["success"] = int(reached and final not in (5, 6) and not res["geo_contact"])

    # freeze: still for > 2 s, farther than 0.5 m from the goal
    still = (v[win] < 0.02) & (dist_goal[win] > 0.5)
    frz, k = 0.0, 0
    tw = w[:, 0]
    while k < len(still):
        if still[k]:
            j = k
            while j + 1 < len(still) and still[j + 1]:
                j += 1
            if tw[j] - tw[k] > 2.0:
                frz += tw[j] - tw[k]
            k = j + 1
        else:
            k += 1
    res["freeze_s"] = round(frz, 2)

    # deviation from the geometric path (first global plan: the planner ignores the semantics)
    if d["plans"] and len(w):
        ref = d["plans"][0][1]
        dev = np.array([pt_line(p[1:3], ref) for p in w])
        res["dev_mean_m"], res["dev_max_m"] = round(float(dev.mean()), 3), round(float(dev.max()), 3)
    else:
        res["dev_mean_m"] = res["dev_max_m"] = ""

    # classic navigation metrics: speed (odometry), cost of the selected trajectory. (No tracking error w.r.t. the
    # global plan: Nav2 replans from the robot pose during the stops, so it is small by construction, and AMCL jumps
    # dominate it; the deviation from the FIRST plan, dev_*, is the meaningful one, in S0.)
    dur = max(t_end - t_goal, 1e-6)
    res["v_mean_mps"] = round(res["path_m"] / dur, 3)
    vw = v[win]
    res["v_max_mps"] = round(float(vw.max()), 3) if len(vw) else ""

    # decision level: selected trajectory of every control cycle while the goal was active
    ev = [e for e in d["evals"] if t_goal <= e["t"] <= t_end and e["poses"] is not None and len(e["poses"])]
    res["dec_n"] = len(ev)
    res["ctrl_hz"] = round(len(ev) / max(t_end - t_goal, 1e-6), 1)
    if ev and objs:
        n_fp = n_c = 0
        for e in ev:
            mo = map_to_odom_at(d["mo"], e["t"]) if d["eval_frame"] != "map" else (0.0, 0.0, 0.0)
            P = [compose(mo, tuple(p)) for p in e["poses"]]
            hit_fp = hit_c = False
            for o in objs:
                for p in P:
                    dc = o.d_centre(p[:2])
                    hit_c |= dc <= o.R
                    # the footprint test is needed only if the centre is within R + circumradius of the robot
                    if not hit_fp and dc <= o.R + CIRCUM and o.d_poly(footprint(*p)) <= o.R:
                        hit_fp = True
                    if hit_fp and hit_c:
                        break
            n_fp += hit_fp
            n_c += hit_c
        res["dec_intr_fp"] = round(n_fp / len(ev), 4)
        res["dec_intr_centre"] = round(n_c / len(ev), 4)
    else:
        res["dec_intr_fp"] = res["dec_intr_centre"] = ""
    # cost of the selected trajectory: total (what DWB minimised) and its GEOMETRIC part (total - semantic term),
    # the only one comparable between configurations (the geometric planner has no semantic term)
    cst = np.array([e["cost"] for e in ev if "cost" in e])
    cgeo = np.array([e["cost"] - e.get("cost_sem", 0.0) for e in ev if "cost" in e])
    res["cost_mean"] = round(float(cst.mean()), 2) if len(cst) else ""
    res["cost_std"] = round(float(cst.std(ddof=1)), 2) if len(cst) > 1 else ""
    res["cost_geo_mean"] = round(float(cgeo.mean()), 2) if len(cgeo) else ""
    res["cost_geo_std"] = round(float(cgeo.std(ddof=1)), 2) if len(cgeo) > 1 else ""
    if ev and ev[0]["has_sem"]:
        res["dec_sem_active"] = round(sum(e["sem_active"] for e in ev) / len(ev), 4)
        res["dec_changed"] = round(sum(e["changed"] for e in ev) / len(ev), 4)
    else:
        res["dec_sem_active"] = res["dec_changed"] = ""

    # perception load
    if d["timing"]:
        tm = np.array(d["timing"])
        for i, k in enumerate(("decode", "detector", "field", "total", "age")):
            res[f"perc_{k}_ms"] = round(float(np.median(tm[:, i])), 1) if tm.shape[1] > i else ""
    else:
        for k in ("decode", "detector", "field", "total", "age"):
            res[f"perc_{k}_ms"] = ""
    res["grid_msgs"] = d["n_grid"]
    # runs that are not trials of the method: goal aborted at once (TF / sensor timeout, < 2 s of control) or the
    # robot never moved (goal next to it). Kept in the CSV, left out of `summary` (see --all).
    if res["dec_n"] < 40:
        res["valid"] = "no: aborted at start"
    elif res["n_goals"] > 1 and not scen.get("goal"):
        res["valid"] = "no: goal changed during the run"
    elif res["path_m"] < 0.5:
        res["valid"] = "no: did not move"
    else:
        res["valid"] = "yes"
    return res, d, tr, (t_goal, t_end)


def map_clearance(mp, w, step=0.05):
    """Minimum signed distance between the robot footprint along the path and the OCCUPIED cells of the static
    map (negative = the footprint overlaps an occupied cell). Path subsampled every `step` m."""
    grid, res, ox, oy = mp
    iy, ix = np.nonzero(grid >= 65)
    if not len(ix):
        return math.inf
    cx, cy = ox + (ix + 0.5) * res, oy + (iy + 0.5) * res
    keep, last = [], None
    for k, p in enumerate(w):
        if last is None or math.hypot(p[1] - last[0], p[2] - last[1]) >= step:
            keep.append(k)
            last = (p[1], p[2])
    best = math.inf
    for k in keep:
        _, x, y, th = w[k]
        near = (np.abs(cx - x) < CIRCUM + 1.5) & (np.abs(cy - y) < CIRCUM + 1.5)
        if not near.any():
            continue
        dx, dy = cx[near] - x, cy[near] - y
        c, s_ = math.cos(th), math.sin(th)
        lx, ly = np.abs(c * dx + s_ * dy), np.abs(-s_ * dx + c * dy)     # cell centres in the robot frame
        ex, ey = lx - ROBOT_L / 2, ly - ROBOT_W / 2
        out = np.hypot(np.maximum(ex, 0), np.maximum(ey, 0))
        ins = np.minimum(np.maximum(ex, ey), 0)                          # negative inside the rectangle
        best = min(best, float(np.min(out + ins)) - res / 2)
    return best


def parse_name(name):
    """S1_asalp_03 -> S1 / asalp / 3;  S1_asalp_11_b (letter added by hand when the number existed) -> rep '11_b'."""
    m = re.match(r"^(S[A-Za-z0-9]*?)_(.+?)_(\d+)(?:_([a-z]))?$", name)
    if not m:
        return {"scenario": "", "config": "", "rep": ""}
    rep = int(m.group(3)) if m.group(4) is None else f"{m.group(3)}_{m.group(4)}"
    return {"scenario": m.group(1), "config": m.group(2), "rep": rep}


COLS = ["run", "scenario", "config", "rep", "valid", "start_xy", "goal_xy", "n_goals", "success", "status", "duration_s", "path_m", "final_dist_m",
        "geo_contact", "geo_min_clear_m", "contact", "intr_fp", "intr_centre", "intr_fp_s", "min_clear_m",
        "clear_cable_m", "clear_person_m", "clear_other_m", "t_close_human_s", "freeze_s",
        "dev_mean_m", "dev_max_m", "v_mean_mps", "v_max_mps",
        "cost_mean", "cost_std", "cost_geo_mean", "cost_geo_std", "dec_n", "ctrl_hz", "dec_intr_fp", "dec_intr_centre", "dec_sem_active",
        "dec_changed", "perc_decode_ms", "perc_detector_ms", "perc_field_ms", "perc_total_ms", "perc_age_ms",
        "grid_msgs"]


def append_csv(path, rows):
    new = not os.path.exists(path)
    old = {}
    if not new:
        with open(path) as f:
            old = {r["run"]: r for r in csv.DictReader(f)}
    for r in rows:
        old[r["run"]] = r                       # re-running a bag replaces its row
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLS, extrasaction="ignore")
        w.writeheader()
        for r in sorted(old.values(), key=lambda r: r["run"]):
            w.writerow(r)


# ------------------------------------------------------------------------------------------------ commands
def cmd_check(a):
    with open_reader(a.bag) as r:
        dur = (r.end_time - r.start_time) * 1e-9
        print(f"{a.bag}: {dur:.1f} s, {r.message_count} messages "
              f"(reader: {'ROS rosbag2_py' if isinstance(r, RosReader) else 'rosbags'})")
        if UNKNOWN_SCHEMAS:
            print(f"  types recorded WITHOUT definition (schema 'unknown'): {', '.join(sorted(UNKNOWN_SCHEMAS))}")
        geometric = "geometric" in Path(a.bag).name
        topics = {c.topic: c for c in r.connections}
        counts = {t: 0 for t in topics}
        times = {t: [] for t in (T_EVAL, T_GRID, T_CMD, f"{NS}/local_plan", f"{NS}/platform/odom/filtered")}
        for c, t_log, _ in r.messages():
            counts[c.topic] += 1
            if c.topic in times:
                times[c.topic].append(t_log * 1e-9)
        ok = True
        for t, rate in EXPECTED.items():
            if geometric and t in NOT_IN_GEOMETRIC:
                continue
            n = counts.get(t, 0)
            hz = n / dur if dur > 0 else 0
            note, active = "", ""
            if t in CONTROLLER_TOPICS and t in times and len(times[t]) > 1:
                # the controller runs only while a goal is active: rate over its own span, not the whole bag
                span = times[t][-1] - times[t][0]
                hz = n / span if span > 0 else 0
                active = f" active {span:.1f} s"
                if span < 2.0:
                    note = "   <- controller ran < 2 s (goal aborted at once?)"
            bad = n == 0 or (rate and hz < rate)
            ok &= not bad
            gap = ""
            if t in times and len(times[t]) > 1:
                gap = f" max gap {np.max(np.diff(times[t])):.2f} s"
            print(f"  {'!!' if bad else 'ok'} {t:55s} {n:6d} msgs {hz:6.1f} Hz{gap}{active}"
                  f"{'   <- MISSING' if n == 0 else ('   <- too slow' if bad else '')}{note}")
        extra = sorted(set(topics) - set(EXPECTED))
        if extra:
            print("  other topics:", ", ".join(f"{t} ({counts[t]})" for t in extra))
        print("USABLE" if ok else "NOT USABLE: see !! above")
        return 0 if ok else 1


def cmd_run(a):
    classes = load_nav_classes(a.nav_classes)
    scen = load_scenario(a.scenario, classes)
    res, *_ = run_metrics(a.bag, scen, a.name)
    for k in COLS:
        if k in res:
            print(f"  {k:18s} {res[k]}")
    if a.csv:
        append_csv(a.csv, [res])
        print(f"-> {a.csv}")


def cmd_batch(a):
    classes = load_nav_classes(a.nav_classes)
    rows, scen_cache = [], {}
    excluded = load_excluded(Path(a.trials) / "excluded.yaml")
    for b in sorted(p for p in Path(a.trials).iterdir() if p.is_dir() and (p / "metadata.yaml").exists()):
        info = parse_name(b.name)
        if not info["scenario"] or (a.only and not re.search(a.only, b.name)):
            continue
        sp = Path(a.scenarios) / f"{info['scenario']}.yaml"
        if not sp.exists():
            print(f"  skip {b.name}: no {sp}")
            continue
        scen_cache.setdefault(sp, load_scenario(sp, classes))
        try:
            res, *_ = run_metrics(b, scen_cache[sp])
        except Exception as e:                       # one broken bag must not stop the batch
            print(f"  FAILED {b.name}: {e}")
            continue
        if b.name in excluded and res["valid"] == "yes":
            res["valid"] = f"no: {excluded[b.name]}"
        print(f"  {b.name:28s} {'' if res['valid'] == 'yes' else '[' + res['valid'] + '] '}"
              f"success {res['success']} contact {res['contact']} path {res['path_m']} m "
              f"duration {res['duration_s']} s min_clear {res['min_clear_m']} freeze {res['freeze_s']} s")
        rows.append(res)
    if rows:
        append_csv(a.csv, rows)
        print(f"{len(rows)} runs -> {a.csv}")


# Table 5. Binary outcomes as counts k/n with Fisher's exact test; continuous ones as mean +- std with the
# Mann-Whitney U test; both two-sided against `geometric` of the same scenario. "-" where the column does not
# apply (no such object in the scenario). The deviation from the geometric path is meaningful only without
# objects (S0, false avoidances): it is printed below the table, for the text, not as a column.
BINARY = [("success", "Success"), ("contact", "Hazard crossed"), ("intr_fp", "Intrusion")]
CONTINUOUS = [("clear_cable_m", "Clear. cable [m]", 2), ("clear_person_m", "Clear. person [m]", 2),
              ("dec_intr_fp", "Intr. dec.", 3),
              ("t_close_human_s", "t<0.5m [s]", 1), ("path_m", "Path [m]", 2), ("duration_s", "Duration [s]", 1),
              ("freeze_s", "Freeze [s]", 1)]
NO_HAZARD_SCENARIOS = ("S0",)          # empty corridor: hazard columns are "-"
# second table: classic navigation metrics (mean +- std over the runs of each configuration). Cost = total cost of
# the trajectory selected by DWB; "geo" = without the semantic term, the part comparable across configurations.
NAV_TABLE = [("path_m", "Path [m]", 2), ("duration_s", "Dur. [s]", 1), ("v_mean_mps", "v mean [m/s]", 3),
             ("v_max_mps", "v max [m/s]", 3), ("cost_geo_mean", "Cost geo mu", 1),
             ("cost_geo_std", "Cost geo sigma", 1), ("cost_mean", "Cost mu", 1), ("cost_std", "Cost sigma", 1)]


def _vals(rows, k):
    return np.array([float(r[k]) for r in rows if r.get(k) not in ("", None)])


def load_excluded(path):
    """excluded.yaml next to the bags: {run: reason}. Runs left out by hand (e.g. localisation lost)."""
    if path and Path(path).exists():
        return {str(k): str(v) for k, v in (yaml.safe_load(open(path)) or {}).items()}
    return {}


PER_RUN = [("success", "Success", "yn"), ("contact", "Hazard crossed", "yn"), ("clear_cable_m", "Clear. cable [m]", 2),
           ("clear_person_m", "Clear. person [m]", 2), ("dec_intr_fp", "Intr. dec. [%]", "pct"),
           ("dec_changed", "Sem. changed [%]", "pct"), ("freeze_s", "Freeze [s]", 1), ("path_m", "Path [m]", 2),
           ("duration_s", "Dur. [s]", 1), ("v_mean_mps", "v mean [m/s]", 3), ("v_max_mps", "v max [m/s]", 3),
           ("cost_geo_mean", "Cost geo mu", 1), ("cost_geo_std", "Cost geo sigma", 1), ("cost_mean", "Cost mu", 1)]


def _fmt(v, how):
    if v in ("", None):
        return "-"
    x = float(v)
    if how == "yn":
        return "yes" if x >= 0.5 else "no"
    if how == "pct":
        return f"{100 * x:.1f}"
    return f"{x:.{how}f}"


def to_latex(head, rows, caption=""):
    def esc(t):
        return (str(t).replace("\\", "\\textbackslash{}").replace("_", "\\_").replace("%", "\\%")
                .replace("±", "$\\pm$").replace("eps", "$\\epsilon$").replace(" mu", " $\\mu$")
                .replace(" sigma", " $\\sigma$"))
    out = ["\\begin{table*}[t]", "\\centering", "\\scriptsize"]
    if caption:
        out.append(f"\\caption{{{esc(caption)}}}")
    out.append("\\begin{tabular}{" + "l" * 2 + "r" * (len(head) - 2) + "}")
    out.append("\\toprule")
    out.append(" & ".join(esc(h) for h in head) + " \\\\")
    out.append("\\midrule")
    for r in rows:
        out.append(" & ".join(esc(c) for c in r) + " \\\\")
    out += ["\\bottomrule", "\\end{tabular}", "\\end{table*}", ""]
    return "\n".join(out)


def cmd_summary(a):
    rows = list(csv.DictReader(open(a.csv)))
    excluded = load_excluded(a.excluded)
    for r in rows:
        if r["run"] in excluded and r.get("valid", "yes") == "yes":
            r["valid"] = f"no: {excluded[r['run']]}"
    latex = []
    if not a.all:
        skip = [r for r in rows if r.get("valid", "yes") != "yes"]
        if skip:
            print("left out (not trials of the method; --all to keep them): " +
                  ", ".join(f"{r['run']} ({r['valid'][4:]})" for r in skip))
        rows = [r for r in rows if r.get("valid", "yes") == "yes"]
    groups = {}
    for r in rows:
        groups.setdefault((r["scenario"], r["config"]), []).append(r)
    try:
        from scipy.stats import fisher_exact, mannwhitneyu
    except ImportError:
        fisher_exact = mannwhitneyu = None
        print("(scipy not installed: no p-values)")
    head = ["Scenario", "Configuration", "N"] + [h for _, h in BINARY] + [h for _, h, _ in CONTINUOUS]
    out = []
    print(" | ".join(head))
    for (s_, c), g in sorted(groups.items()):
        ref = groups.get((s_, "geometric")) if c != "geometric" else None
        line = [s_, c, str(len(g))]
        for k, _ in BINARY:
            x = _vals(g, k)
            if s_ in NO_HAZARD_SCENARIOS and k != "success" or not len(x):
                line.append("-")
                continue
            cell = f"{int(x.sum())}/{len(x)}"
            if fisher_exact and ref:
                y = _vals(ref, k)
                if len(y):
                    p = fisher_exact([[int(x.sum()), len(x) - int(x.sum())],
                                      [int(y.sum()), len(y) - int(y.sum())]], alternative="two-sided")[1]
                    cell += f" (p={p:.3f})"
            line.append(cell)
        for k, _, dec in CONTINUOUS:
            x = _vals(g, k)
            if not len(x):
                line.append("-")
                continue
            cell = f"{x.mean():.{dec}f} ± {x.std(ddof=1) if len(x) > 1 else 0:.{dec}f}"
            if mannwhitneyu and ref:
                y = _vals(ref, k)
                if len(y) and np.ptp(np.r_[x, y]) > 0:
                    cell += f" (p={mannwhitneyu(x, y, alternative='two-sided').pvalue:.3f})"
            line.append(cell)
        out.append(line)
        print(" | ".join(line))
    # navigation table
    head2 = ["Scenario", "Configuration", "N"] + [h for _, h, _ in NAV_TABLE]
    out2 = []
    print()
    print(" | ".join(head2))
    for (s_, c), g in sorted(groups.items()):
        line = [s_, c, str(len(g))]
        for k, _, dec in NAV_TABLE:
            x = _vals(g, k)
            line.append(f"{x.mean():.{dec}f} ± {x.std(ddof=1) if len(x) > 1 else 0:.{dec}f}" if len(x) else "-")
        out2.append(line)
        print(" | ".join(line))
    print()
    # for the text: deviation from the geometric path in the empty corridor (false avoidances)
    for (s_, c), g in sorted(groups.items()):
        if s_ in NO_HAZARD_SCENARIOS:
            x = _vals(g, "dev_max_m")
            if len(x):
                print(f"{s_} {c}: max deviation from the geometric path {x.mean():.2f} ± "
                      f"{x.std(ddof=1) if len(x) > 1 else 0:.2f} m (n={len(x)})")
    if a.per_run:
        head3 = ["Run", "Configuration"] + [h for _, h, _ in PER_RUN]
        out3 = [[r["run"], r["config"]] + [_fmt(r.get(k), how) for k, _, how in PER_RUN]
                for r in sorted(rows, key=lambda r: (r["scenario"], r["config"] != "geometric", r["run"]))]
        print(" | ".join(head3))
        for line in out3:
            print(" | ".join(line))
        print()
        latex.append(to_latex(head3, out3, "Pilot trials, one row per run"))
    if a.latex:
        latex.insert(0, to_latex(head, out, "Closed-loop trials: safety (k/n with Fisher exact test, "
                                             "mean ± std with Mann-Whitney U, against the geometric planner)"))
        latex.insert(1, to_latex(head2, out2, "Closed-loop trials: navigation metrics (mean ± std)"))
        Path(a.latex).write_text("\n".join(latex))
        print(f"-> {a.latex}")
    # runs that were not successful for reasons other than the hazard (to check by hand)
    bad = [r["run"] for r in rows if r.get("geo_contact") == "1"]
    if bad:
        print("geometric collision (footprint into an occupied map cell):", ", ".join(bad))
    if a.out:
        with open(a.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(head)
            w.writerows(out)
        nav_out = str(Path(a.out).with_name(Path(a.out).stem + "_nav.csv"))
        with open(nav_out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(head2)
            w.writerows(out2)
        print(f"-> {a.out}, {nav_out}")


def cmd_plot(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    classes = load_nav_classes(a.nav_classes)
    scen = load_scenario(a.scenario, classes)
    fig, ax = plt.subplots(figsize=(7, 7))
    colors = {"geometric": "k", "closed": "tab:orange", "asalp": "tab:blue", "asalp_nomem": "tab:cyan"}
    drawn_map, labels = False, set()
    xs, ys = [], []
    for b in a.bags:
        res, d, tr, (t0, t1) = run_metrics(b, scen)
        if d["map"] is not None and not drawn_map:
            g, res_m, ox, oy = d["map"]
            img = np.where(g < 0, 0.85, np.where(g > 50, 0.0, 1.0))
            ax.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower",
                      extent=[ox, ox + g.shape[1] * res_m, oy, oy + g.shape[0] * res_m], zorder=0)
            drawn_map = True
        if a.fixed_amcl and len(d["mo"]):
            # one map->odom correction (the one at the goal time) for the whole run: the path is the continuous
            # odometry placed on the map, without the jumps of every AMCL update (drift over a few metres: cm)
            mo0 = map_to_odom_at(d["mo"], t0)
            ob = d["ob"]
            tr = np.array([(t, *compose(mo0, (x, y, th))) for t, x, y, th in ob])
        w = tr[(tr[:, 0] >= t0) & (tr[:, 0] <= t1)]
        cfg = res["config"] or Path(b).name
        lab = cfg if cfg not in labels else None
        labels.add(cfg)
        ax.plot(w[:, 1], w[:, 2], color=colors.get(cfg, None), lw=1.5, label=lab, zorder=3)
        xs += list(w[:, 1])
        ys += list(w[:, 2])
    for o in scen["objs"]:
        if o.band:
            for p in o.line:
                ax.add_patch(Circle(p, o.R, color="tab:red", alpha=0.15, lw=0, zorder=1))
            if len(o.line) > 1 and not o.cloud:
                ln = o.line
                for j in range(len(ln) - 1):     # band: discs every 0.05 m along the polyline
                    n = max(2, int(np.linalg.norm(ln[j + 1] - ln[j]) / 0.05))
                    for t in np.linspace(0, 1, n):
                        ax.add_patch(Circle(ln[j] + t * (ln[j + 1] - ln[j]), o.R, color="tab:red", alpha=0.03,
                                            lw=0, zorder=1))
            if o.cloud:
                ax.plot(o.line[:, 0], o.line[:, 1], ".", color="tab:red", ms=3, zorder=2)
            else:
                ax.plot(o.line[:, 0], o.line[:, 1], color="tab:red", lw=2.5, zorder=2)
        else:
            ax.add_patch(Circle(o.line[0], o.R, fill=False, ec="tab:red", ls="--", zorder=2))
            ax.add_patch(Circle(o.line[0], o.body, color="tab:red", zorder=2))
        xs += list(o.line[:, 0])
        ys += list(o.line[:, 1])
    if scen.get("goal"):
        ax.plot(*scen["goal"][:2], marker="*", ms=14, color="gold", mec="k", zorder=4)
    if xs:
        m = 1.0
        ax.set_xlim(min(xs) - m, max(xs) + m)
        ax.set_ylim(min(ys) - m, max(ys) + m)
    ax.set_aspect("equal")
    ax.set_xlabel("x map [m]")
    ax.set_ylabel("y map [m]")
    ax.set_title(scen.get("scenario", ""))
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(a.out, dpi=200)
    print(f"-> {a.out}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--nav-classes", default=None, help="nav_classes.yaml (default: ../config/nav_classes.yaml)")
    p.add_argument("--backend", choices=["auto", "ros", "rosbags"], default="auto",
                   help="auto: the ROS reader if ROS is sourced, else rosbags")
    sp = p.add_subparsers(dest="cmd", required=True)
    s = sp.add_parser("check")
    s.add_argument("bag")
    s = sp.add_parser("run")
    s.add_argument("bag")
    s.add_argument("--scenario", required=True)
    s.add_argument("--csv")
    s.add_argument("--name")
    s = sp.add_parser("batch")
    s.add_argument("trials")
    s.add_argument("--scenarios", required=True, help="folder with S0.yaml, S1.yaml, ...")
    s.add_argument("--csv", required=True)
    s.add_argument("--only", help="regex on the folder name, e.g. '^S1_'")
    s = sp.add_parser("summary")
    s.add_argument("csv")
    s.add_argument("--all", action="store_true", help="also the runs marked valid = no")
    s.add_argument("--excluded", help="excluded.yaml {run: reason}: runs left out by hand (also read by batch "
                                      "from the trials folder)")
    s.add_argument("--per-run", action="store_true", help="also a table with one row per run")
    s.add_argument("--latex", help="write the tables as LaTeX (booktabs) to this file")
    s.add_argument("--out")
    s = sp.add_parser("plot")
    s.add_argument("bags", nargs="+")
    s.add_argument("--scenario", required=True)
    s.add_argument("--out", required=True)
    s.add_argument("--fixed-amcl", action="store_true",
                   help="draw the odometry with ONE map->odom correction (no AMCL jumps): for the paper figure")
    a = p.parse_args(argv)
    global BACKEND
    BACKEND = a.backend
    return {"check": cmd_check, "run": cmd_run, "batch": cmd_batch, "summary": cmd_summary,
            "plot": cmd_plot}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
