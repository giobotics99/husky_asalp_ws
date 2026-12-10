#!/usr/bin/env python3
"""Mapping run -> frames for the vocabulary viewer (paper Sec. 3.2: "the sequence, subsampled to one frame in
five, with the depth and the camera pose of each frame, forms the set V shown to the operator").

From the bag of record_mapping.sh (front RGB, its calibration, the camera_0 point cloud, TF, odometry) it writes:

  <out>/rgb/f_000000.jpg ...     every --every-th RGB frame, the ORIGINAL JPEG bytes (no re-encoding); this folder
                                 alone is what the viewer used so far (same images as bag_to_images.py, fewer)
  <out>/points/f_000000.npz      the cloud closest in time, projected on that image exactly as the robot node does
                                 (cloud frame -> RGB optical frame with the static TF, RGB calibration + distortion):
                                   u, v      pixel of every point (int16)
                                   xyz       the point in the ROBOT frame (--robot-frame, x forward, y left, z up)
                                 -> depth of a mask = its pixels, height filter of the field = xyz[:, 2]
  <out>/frames.csv               idx, image file, stamp, cloud offset [ms], points, robot pose in odom (x, y, yaw)
  <out>/calibration.yaml         RGB K, D, model, size; camera pose in the robot frame (R, t)
  <out>/README.txt               this description

Usage (NUC, ROS sourced, or any PC with the `rosbags` library, see nav_metrics.py):
  python3 bag_to_viewer_frames.py ~/asalp_data/mapping/area_piano_terra --out ~/asalp_data/viewer/area_piano_terra
Options: --every 5 (paper), --max-dt 0.15 s (cloud-image pairing), --max-range 8 m, --robot-frame base_footprint.
"""
import argparse
import csv
import math
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav_metrics as nm                                  # noqa: E402  (bag readers: ROS or rosbags)
try:                                                     # projection.py imports rclpy.qos (for the robot node only)
    import rclpy.qos  # noqa: F401
except ImportError:                                      # no ROS here (rosbags backend): a stub is enough
    import types
    _q = types.ModuleType("rclpy.qos")
    _q.DurabilityPolicy = _q.QoSProfile = _q.ReliabilityPolicy = None
    sys.modules.setdefault("rclpy", types.ModuleType("rclpy"))
    sys.modules["rclpy.qos"] = _q
from perception_ai.projection import Projector, calib_from_msg, cloud_xyz   # noqa: E402

NS = "/a300_00062"
T_RGB = f"{NS}/oak_d_pro_w_front/image_color/compressed"
T_CAL = f"{NS}/oak_d_pro_w_front/image_color/calibration"
T_CLOUD = f"{NS}/sensors/camera_0/pointcloud"
T_TF, T_TFS = f"{NS}/tf", f"{NS}/tf_static"


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def mat(tr):
    q, p = tr.transform.rotation, tr.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [p.x, p.y, p.z]
    return M


class StaticTF:
    """Static transform tree from /tf_static: T(target <- source) by walking the tree both ways."""

    def __init__(self):
        self.edges = {}                                  # child -> (parent, T parent<-child)

    def add(self, tr):
        self.edges[nm.strip(tr.child_frame_id)] = (nm.strip(tr.header.frame_id), mat(tr))

    def to_root(self, f):
        T, chain = np.eye(4), [f]
        while f in self.edges:
            p, M = self.edges[f]
            T = M @ T
            f = p
            chain.append(f)
        return T, chain

    def lookup(self, target, source):
        Ts, cs = self.to_root(source)
        Tt, ct = self.to_root(target)
        if cs[-1] != ct[-1]:
            raise KeyError(f"no static TF between {source} and {target} (roots {cs[-1]}, {ct[-1]})")
        return np.linalg.inv(Tt) @ Ts


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--out", required=True)
    ap.add_argument("--every", type=int, default=5, help="keep one RGB frame every N (paper: 5)")
    ap.add_argument("--max-dt", type=float, default=0.15, help="max |t_cloud - t_image| [s]")
    ap.add_argument("--max-range", type=float, default=8.0)
    ap.add_argument("--robot-frame", default="base_footprint", help="frame of xyz (falls back to base_link)")
    ap.add_argument("--backend", choices=["auto", "ros", "rosbags"], default="auto")
    a = ap.parse_args(argv)
    nm.BACKEND = a.backend
    out = Path(a.out)
    (out / "rgb").mkdir(parents=True, exist_ok=True)
    (out / "points").mkdir(parents=True, exist_ok=True)

    # pass 1: stamps (bag time) of images and clouds, static TF, calibration, odometry
    st, calib, rgb_t, cloud_t, odom = StaticTF(), None, [], [], []
    with nm.open_reader(a.bag) as r:
        conns = [c for c in r.connections if c.topic in (T_RGB, T_CAL, T_CLOUD, T_TF, T_TFS)]
        for c, t, raw in r.messages(connections=conns):
            if c.topic == T_RGB:
                rgb_t.append(t * 1e-9)
            elif c.topic == T_CLOUD:
                cloud_t.append(t * 1e-9)
            elif c.topic == T_TFS or c.topic == T_TF:
                if not r.can_decode(c.msgtype):
                    continue
                m = r.deserialize(raw, c.msgtype)
                for tr in m.transforms:
                    if c.topic == T_TFS:
                        st.add(tr)
                    elif nm.strip(tr.header.frame_id) == "odom" and nm.strip(tr.child_frame_id) == "base_link":
                        q = tr.transform.rotation
                        odom.append((stamp(tr.header), tr.transform.translation.x, tr.transform.translation.y,
                                     nm.yaw_of(q)))
            elif c.topic == T_CAL and calib is None and r.can_decode(c.msgtype):
                calib = calib_from_msg(r.deserialize(raw, c.msgtype))
    if calib is None:
        raise SystemExit(f"no calibration on {T_CAL}: cannot project the cloud on the image")
    if not rgb_t or not cloud_t:
        raise SystemExit("no RGB images or no point clouds in the bag")
    odom = np.array(sorted(odom)).reshape(-1, 4)
    cloud_t = np.array(cloud_t)
    keep = set(range(0, len(rgb_t), max(1, a.every)))
    pair = {}                                            # rgb index -> cloud index
    for i in keep:
        j = int(np.argmin(np.abs(cloud_t - rgb_t[i])))
        if abs(cloud_t[j] - rgb_t[i]) <= a.max_dt:
            pair[i] = j
    want_cloud = {j: i for i, j in pair.items()}
    print(f"{len(rgb_t)} images, {len(cloud_t)} clouds -> {len(keep)} frames (1 every {a.every}), "
          f"{len(pair)} with a cloud within {a.max_dt * 1000:.0f} ms")

    # pass 2: write images, project the paired clouds
    robot_frame = a.robot_frame
    rows, imgs, done, proj, T_rgb_cloud, T_rob_cloud, cam_pose = {}, {}, {}, None, None, None, None
    ki = kc = 0
    with nm.open_reader(a.bag) as r:
        conns = [c for c in r.connections if c.topic in (T_RGB, T_CLOUD)]
        for c, t, raw in r.messages(connections=conns):
            if c.topic == T_RGB:
                i, ki = ki, ki + 1
                if i not in keep:
                    continue
                m = r.deserialize(raw, c.msgtype)
                name = f"f_{len(rows):06d}"
                (out / "rgb" / f"{name}.jpg").write_bytes(bytes(m.data))
                ts = stamp(m.header)
                k = int(np.searchsorted(odom[:, 0], ts)) if len(odom) else -1
                pose = odom[min(max(k, 0), len(odom) - 1), 1:4] if len(odom) else (math.nan,) * 3
                rows[i] = {"idx": len(rows), "image": f"rgb/{name}.jpg", "stamp": f"{ts:.6f}",
                           "rgb_frame": nm.strip(m.header.frame_id), "cloud_dt_ms": "", "points": 0,
                           "odom_x": f"{pose[0]:.3f}", "odom_y": f"{pose[1]:.3f}", "odom_yaw": f"{pose[2]:.4f}"}
                if i in pair:
                    imgs[i] = (name, bytes(m.data), ts)
            else:
                j, kc = kc, kc + 1
                if j not in want_cloud:
                    continue
                i = want_cloud[j]
                done[j] = (r.deserialize(raw, c.msgtype), t * 1e-9)
            # process every image whose cloud is available
            for i in [i for i in list(imgs) if pair[i] in done]:
                name, jpg, ts = imgs.pop(i)
                cm, tc = done.pop(pair[i])
                h, w = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2).shape
                h, w = 2 * h, 2 * w
                if proj is None or (proj.w, proj.h) != (w, h):
                    proj = Projector(calib, w, h, True)
                    rgb_frame = rows[i]["rgb_frame"] or nm.strip(calib["frame"])
                    cloud_frame = nm.strip(cm.header.frame_id)
                    T_rgb_cloud = st.lookup(rgb_frame, cloud_frame)
                    try:
                        T_rob_cloud = st.lookup(robot_frame, cloud_frame)
                    except KeyError:
                        robot_frame = "base_link"
                        T_rob_cloud = st.lookup(robot_frame, cloud_frame)
                    cam_pose = st.lookup(robot_frame, rgb_frame)
                P = cloud_xyz(cm).reshape(-1, 3).astype(np.float64)
                P = P[np.isfinite(P).all(1)]
                P = P[np.linalg.norm(P, axis=1) <= a.max_range]
                Pc = P @ T_rgb_cloud[:3, :3].T + T_rgb_cloud[:3, 3]
                u, v, ok = proj.project(Pc)
                X = P[ok] @ T_rob_cloud[:3, :3].T + T_rob_cloud[:3, 3]
                np.savez_compressed(out / "points" / f"{name}.npz", u=u[ok].astype(np.int16),
                                    v=v[ok].astype(np.int16), xyz=X.astype(np.float32))
                rows[i]["cloud_dt_ms"] = f"{(tc - ts) * 1000:.0f}"
                rows[i]["points"] = int(ok.sum())
    with open(out / "frames.csv", "w", newline="") as f:
        cols = ["idx", "image", "stamp", "cloud_dt_ms", "points", "odom_x", "odom_y", "odom_yaw", "rgb_frame"]
        wr = csv.DictWriter(f, fieldnames=cols)
        wr.writeheader()
        for i in sorted(rows):
            wr.writerow(rows[i])
    info = {"bag": str(Path(a.bag).resolve()), "every": a.every, "robot_frame": robot_frame,
            "rgb": {"K": calib["K"].tolist(), "D": [float(x) for x in calib["D"]], "model": calib["model"],
                    "calib_size": [calib["w"], calib["h"]], "image_size": [proj.w, proj.h] if proj else None},
            "camera_in_robot": {"R": cam_pose[:3, :3].tolist(), "t": cam_pose[:3, 3].tolist()}
            if cam_pose is not None else None}
    yaml.safe_dump(info, open(out / "calibration.yaml", "w"), sort_keys=False)
    (out / "README.txt").write_text(__doc__)
    n_pts = [rows[i]["points"] for i in rows]
    print(f"-> {out}: {len(rows)} images, {sum(1 for n in n_pts if n)} with points "
          f"(median {int(np.median([n for n in n_pts if n])) if any(n_pts) else 0} points per frame), "
          f"robot frame {robot_frame}")
    if cam_pose is not None:
        zc = cam_pose[:3, 2]                          # optical axis of the RGB camera in the robot frame
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -zc[2]))))
        print(f"   RGB camera in {robot_frame}: t = {np.round(cam_pose[:3, 3], 3).tolist()} m, "
              f"pitched down {pitch:.1f} deg (from the URDF/TF: check with the tape measure for the paper)")


if __name__ == "__main__":
    main()
