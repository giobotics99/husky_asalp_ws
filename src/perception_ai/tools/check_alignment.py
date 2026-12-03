#!/usr/bin/env python3
"""Check how the OAK-D point cloud falls on the RGB image (TODO step 1.2), without the detector.

Takes one RGB frame, the nearest cloud and the RGB calibration, and saves one PNG with three panels, cloud points
coloured by distance (red = near, blue = far) over the image:
  1. proportional: cloud pixel (u, v) -> image pixel (u * W/320, v * H/200), what the node did before;
  2. projection without distortion (pinhole K);
  3. projection with distortion (K + rational_polynomial d) -> what the node does with project_to_rgb: true.
The right panel is good if the colour edges follow the object edges (person, chair legs, a box on the floor).
Edge score: the depth edges of the cloud (jumps > 0.3 m) projected on the image must land on image edges (Canny):
the panel with the highest score is the right one; the chance level is printed for comparison.

    source ~/husky_asalp_ws/install/setup.bash
    python3 ~/husky_asalp_ws/src/perception_ai/tools/check_alignment.py --out ~/asalp/check_alignment.png
"""
import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, PointCloud2
from tf2_ros import Buffer, TransformListener

from perception_ai.projection import Projector, calib_from_msg, cloud_xyz, subscribe_calibration, tf_to_Rt

NS = "/a300_00062"


class Grab(Node):
    def __init__(self, a):
        super().__init__("check_alignment")
        self.imgs, self.clouds, self.calib = [], [], None
        self.create_subscription(CompressedImage, a.rgb, lambda m: self.imgs.append(m), 10)
        self.create_subscription(PointCloud2, a.cloud, lambda m: self.clouds.append(m), 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.calib_topic = a.calib
        self.calib_sub = False

    def on_calib(self, m):
        self.calib = calib_from_msg(m)


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def colours(d, near=0.3, far=5.0):
    x = np.clip((d - near) / (far - near), 0, 1)
    return cv2.applyColorMap((255 * (1 - x)).astype(np.uint8).reshape(-1, 1), cv2.COLORMAP_JET).reshape(-1, 3)


def draw(img, u, v, d, title):
    out = (img * 0.6).astype(np.uint8)
    for (x, y), c in zip(np.stack([u, v], 1), colours(d)):
        cv2.circle(out, (int(x), int(y)), 2, tuple(int(k) for k in c), -1)
    cv2.putText(out, title, (15, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 3)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rgb", default=NS + "/oak_d_pro_w_front/image_color/compressed")
    ap.add_argument("--cloud", default=NS + "/sensors/camera_0/pointcloud")
    ap.add_argument("--calib", default=NS + "/oak_d_pro_w_front/image_color/calibration")
    ap.add_argument("--out", default=os.path.expanduser("~/asalp/check_alignment.png"))
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--step", type=int, default=2, help="draw one cloud point every STEP rows and columns")
    ap.add_argument("--jump", type=float, default=0.3, help="depth jump between neighbouring points = 3D edge [m]")
    ap.add_argument("--tol", type=int, default=4, help="tolerance around the image edges [px]")
    a = ap.parse_args()

    rclpy.init(args=["--ros-args", "-r", f"/tf:={NS}/tf", "-r", f"/tf_static:={NS}/tf_static"])
    n = Grab(a)
    t0 = time.time()
    while time.time() - t0 < a.seconds or n.calib is None or not n.imgs or not n.clouds:
        if not n.calib_sub:
            n.calib_sub = subscribe_calibration(n, n.calib_topic, n.on_calib)
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() - t0 > 30:
            raise SystemExit(f"after 30 s: rgb {len(n.imgs)} cloud {len(n.clouds)} calibration {n.calib is not None}")

    # last image and its nearest cloud
    im = n.imgs[-1]
    cl = min(n.clouds, key=lambda c: abs(stamp(c) - stamp(im)))
    img = cv2.imdecode(np.frombuffer(im.data, np.uint8), cv2.IMREAD_COLOR)
    H, W = img.shape[:2]
    rgb_frame = im.header.frame_id or n.calib["frame"]
    tr = n.tf.lookup_transform(rgb_frame, cl.header.frame_id, Time(), Duration(seconds=2.0))
    R, t = tf_to_Rt(tr)
    c = n.calib
    print(f"image {W}x{H} frame {rgb_frame} | cloud {cl.width}x{cl.height} frame {cl.header.frame_id} | "
          f"|dt| {abs(stamp(cl) - stamp(im)) * 1000:.0f} ms")
    print(f"calibration {c['w']}x{c['h']} {c['model']} K fx {c['K'][0, 0]:.1f} fy {c['K'][1, 1]:.1f} "
          f"cx {c['K'][0, 2]:.1f} cy {c['K'][1, 2]:.1f} | d {np.round(c['D'], 3).tolist()}")
    print(f"TF {rgb_frame} <- {cl.header.frame_id}: t {np.round(t, 3).tolist()}")

    xyz = cloud_xyz(cl)[::a.step, ::a.step]
    hg, wg = np.indices(xyz.shape[:2])
    P = xyz.reshape(-1, 3)
    ok = np.isfinite(P).all(1)
    P, gv, gu = P[ok], hg.ravel()[ok] * a.step, wg.ravel()[ok] * a.step
    d = np.linalg.norm(P, axis=1)
    print(f"valid cloud points drawn: {len(P)} (distance median {np.median(d):.2f} m)")

    # edge score: 3D depth edges of the cloud (front side of a jump > --jump m between neighbours) projected on the
    # image must land on image edges (Canny, widened by --tol px). chance = share of the image covered by edges.
    full = cloud_xyz(cl)
    dd = np.linalg.norm(full, axis=2)
    gi, gj = np.indices(dd.shape)
    E, Ei, Ej = [], [], []
    for sl0, sl1 in (((slice(None), slice(None, -1)), (slice(None), slice(1, None))),
                     ((slice(None, -1), slice(None)), (slice(1, None), slice(None)))):
        a0, a1 = dd[sl0], dd[sl1]
        jump = np.isfinite(a0) & np.isfinite(a1) & (np.abs(a0 - a1) > a.jump)
        near0 = (a0 <= a1)[jump]                       # keep the front point of each jump
        for arr, out in ((full, E), (gi, Ei), (gj, Ej)):
            out.append(np.where(near0[:, None] if arr.ndim == 3 else near0, arr[sl0][jump], arr[sl1][jump]))
    E, Ei, Ej = np.concatenate(E), np.concatenate(Ei), np.concatenate(Ej)
    gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    edges = cv2.dilate(cv2.Canny(gray, 40, 120), np.ones((2 * a.tol + 1, 2 * a.tol + 1), np.uint8)) > 0
    print(f"depth edge points: {len(E)} | image covered by edges (chance level): {edges.mean() * 100:.0f}%")

    def score(u, v, inside):
        return edges[v[inside], u[inside]].mean() * 100 if inside.any() else float("nan")

    panels = [draw(img, (gu * W / cl.width).astype(int), (gv * H / cl.height).astype(int), d, "1 proportional")]
    up, vp = (Ej * W / cl.width).astype(int), (Ei * H / cl.height).astype(int)
    print(f"1 proportional: edge score {score(up, vp, np.ones(len(up), bool)):.0f}%")
    for dist, title in ((False, "2 projection, no distortion"), (True, "3 projection + distortion")):
        pr = Projector(c, W, H, dist)
        u, v, inside = pr.project(P @ R.T + t)
        ue, ve, ie = pr.project(E @ R.T + t)
        print(f"{title}: {inside.mean() * 100:.0f}% of the points inside the image, edge score {score(ue, ve, ie):.0f}%")
        panels.append(draw(img, u[inside], v[inside], d[inside], title))
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    base = os.path.splitext(a.out)[0]
    cv2.imwrite(a.out, cv2.resize(np.hstack(panels), None, fx=0.5, fy=0.5))
    for k, p in enumerate(panels, 1):
        cv2.imwrite(f"{base}_{k}.png", p)                # full resolution, to zoom in
    cv2.imwrite(base + "_rgb.png", img)
    print(f"saved {a.out}, the panels at full resolution {base}_1/2/3.png and the plain image {base}_rgb.png")
    print("the panel with the highest edge score is the right one (well above the chance level)")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
