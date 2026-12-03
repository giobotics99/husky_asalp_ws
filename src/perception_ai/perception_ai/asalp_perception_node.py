#!/usr/bin/env python3
"""A-SALP perception node (ROS 2 Jazzy, Husky A300).

At every RGB + point-cloud pair from the front OAK-D:
  1. detector: YOLOE with the SITE VOCABULARY exported by the viewer (operator words, visual examples, per-class
     thresholds, navigation classes) -- `mode: asalp`; or a closed-set YOLO-seg with COCO labels mapped to the
     navigation classes -- `mode: closed` (baseline of Table 3). A TensorRT .engine exported with
     tools/export_engine.py (vocabulary baked in) is loaded the same way;
  2. instance masks (at image resolution) -> points of the organised point cloud (or of the aligned depth image)
     -> robot frame with the TF AT THE IMAGE STAMP;
  3. semantic field exactly as in the paper (perception_ai/asalp_field.py): height filter, disc (rule C) or band
     footprint, weight of the navigation class, max merge;
  4. publishes salp_msgs/SemanticGrid (robot frame, image stamp, costs[gy * width + gx]) for the SemanticCritic,
     and perception/timing = [decode, detector, field, total, age] in ms (age = publish time - image stamp).
"""
import os
import time

import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from salp_msgs.msg import SemanticGrid
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from perception_ai.asalp_field import FieldBuilder, NavClasses, load_site_vocabulary, set_vocabulary


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cloud_xyz(msg):
    """Organised PointCloud2 -> (H, W, 3) float32 (NaN where invalid), whatever the point step."""
    off = {f.name: f.offset for f in msg.fields}
    if not {"x", "y", "z"} <= off.keys():
        raise ValueError("point cloud without x, y, z")
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, np.uint8)
    xyz = np.empty((n, 3), np.float32)
    for k, c in enumerate("xyz"):
        xyz[:, k] = np.ndarray((n,), np.float32, buf, off[c], (msg.point_step,))
    return xyz.reshape(msg.height, msg.width, 3)


class AsalpPerception(Node):
    def __init__(self):
        super().__init__("asalp_perception")
        P = self.declare_parameter
        P("mode", "asalp")                    # asalp | closed
        P("model", "yoloe-26s-seg.pt")        # .pt or .engine (tools/export_engine.py)
        P("site_vocabulary", "")              # site_vocabulary_<site>.yaml from the viewer (mode asalp)
        P("nav_classes", "")                  # config/nav_classes.yaml (frozen weights, radii, half depths)
        P("closed_class_map", "")             # config/coco_to_nav.yaml (mode closed)
        P("closed_threshold", 0.40)
        P("imgsz", 640)
        P("device", "")                       # '' = cuda:0 if available, else cpu
        P("rgb_topic", "/a300_00062/oak_d_pro_w_front/image_color/compressed")
        P("rgb_compressed", True)
        P("geometry_source", "pointcloud")    # pointcloud | depth
        P("pointcloud_topic", "/a300_00062/sensors/camera_0/pointcloud")
        P("depth_topic", "")
        P("camera_info_topic", "")
        P("depth_scale", 0.001)               # depth image units -> m (uint16 mm)
        P("robot_frame", "base_footprint")    # z = 0 on the floor: required by the height filter
        P("grid_topic", "/perception/semantic_grid")
        P("grid_resolution", 0.05)
        P("grid_size_m", 6.0)
        P("robot_height", 0.80)               # TODO measure on the A300 (top of the robot incl. sensor arch)
        P("z_min", -0.15)
        P("z_margin", 0.10)
        P("band_step", 0.10)
        P("band_max_cells", 300)
        P("forward_percentile", 10.0)
        P("min_points", 20)
        P("max_points_per_instance", 5000)
        P("max_range", 8.0)
        P("sync_slop", 0.05)
        P("sensor_qos", False)
        P("tf_timeout", 0.05)
        P("publish_debug_image", False)
        g = lambda k: self.get_parameter(k).value  # noqa: E731

        self.mode = g("mode")
        self.bridge = CvBridge()
        nav_file = g("nav_classes")
        if not nav_file:
            raise RuntimeError("set nav_classes:=<config/nav_classes.yaml>")
        nav = NavClasses(yaml.safe_load(open(nav_file))["nav_classes"])
        self.field = FieldBuilder(nav, g("grid_resolution"), g("grid_size_m"), g("robot_height"), g("z_min"),
                                  g("z_margin"), g("band_step"), g("band_max_cells"), g("forward_percentile"),
                                  g("min_points"))
        self.max_pts = int(g("max_points_per_instance"))
        self.max_range = float(g("max_range"))
        self.robot_frame = g("robot_frame")
        self.tf_timeout = Duration(seconds=float(g("tf_timeout")))
        self.imgsz = int(g("imgsz"))
        self._load_model(g("model"), g("device"), g("site_vocabulary"), g("closed_class_map"), g("closed_threshold"))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.grid_pub = self.create_publisher(SemanticGrid, g("grid_topic"), 10)
        self.timing_pub = self.create_publisher(Float32MultiArray, "/perception/timing", 10)
        self.debug_pub = self.create_publisher(Image, "/perception/segmented_image", 2) if g("publish_debug_image") else None

        qos = qos_profile_sensor_data if g("sensor_qos") else 10
        rgb_type = CompressedImage if g("rgb_compressed") else Image
        self.rgb_compressed = bool(g("rgb_compressed"))
        self.geom = g("geometry_source")
        rgb_sub = Subscriber(self, rgb_type, g("rgb_topic"), qos_profile=qos)
        if self.geom == "pointcloud":
            geo_sub = Subscriber(self, PointCloud2, g("pointcloud_topic"), qos_profile=qos)
        else:
            geo_sub = Subscriber(self, Image, g("depth_topic"), qos_profile=qos)
            self.K = None
            self.depth_scale = float(g("depth_scale"))
            self.create_subscription(CameraInfo, g("camera_info_topic"), self._on_info, 10)
        self.sync = ApproximateTimeSynchronizer([rgb_sub, geo_sub], 5, float(g("sync_slop")))
        self.sync.registerCallback(self._on_frame)
        self.n_frames, self.n_tf_fallback, self.t_acc = 0, 0, np.zeros(5)
        self.get_logger().info(f"A-SALP perception ready: mode={self.mode} model={g('model')} classes={len(self.thr)} "
                               f"rgb={g('rgb_topic')} geometry={self.geom} frame={self.robot_frame} "
                               f"grid={self.field.n}x{self.field.n}@{self.field.res} m")

    # ------------------------------------------------------------------ model
    def _load_model(self, path, device, vocab_file, closed_map, closed_thr):
        import torch
        from ultralytics import YOLO, YOLOE
        self.device = device or ("cuda:0" if torch.cuda.is_available() else "cpu")
        self.half = self.device.startswith("cuda")
        engine = path.endswith((".engine", ".onnx")) or os.path.isdir(path)
        if self.mode == "asalp":
            if not vocab_file:
                raise RuntimeError("mode asalp needs site_vocabulary:=<site_vocabulary_<site>.yaml>")
            voc, classes = load_site_vocabulary(vocab_file)
            if engine:
                self.model = YOLO(path, task="segment")
            else:
                self.model = YOLOE(path)
                set_vocabulary(self.model, classes)
            self.thr = {c["name"]: c["threshold"] for c in classes}
            self.nav_of = {c["name"]: c["nav"] for c in classes}
            self.get_logger().info(f"site vocabulary {voc.get('site')} (sha1 {voc.get('sha1')}): " + ", ".join(
                f"{c['name']}={c['prompt'] if c['mode'] == 'text' else c['mode']}@{c['threshold']:g}->{c['nav']}"
                for c in classes))
        else:
            self.model = YOLO(path, task="segment") if engine else YOLO(path)
            cmap = yaml.safe_load(open(closed_map))["coco_to_nav"] if closed_map else {}
            self.nav_of = {name: cmap.get(name) for name in self.model.names.values()}
            self.thr = {name: float(closed_thr) for name in self.model.names.values()}
        missing = [n for n in self.thr if n not in set(self.model.names.values())]
        if missing:
            self.get_logger().warn(f"classes of the vocabulary not in the model (engine exported with another vocabulary?): {missing}")
        self.conf = max(0.01, min(self.thr.values())) if self.thr else 0.25
        dummy = np.zeros((480, 640, 3), np.uint8)
        for _ in range(3):   # warm-up: the first calls allocate memory and load kernels
            self.model.predict(dummy, imgsz=self.imgsz, conf=self.conf, device=self.device, half=self.half,
                               verbose=False, retina_masks=True)

    def _on_info(self, msg):
        k = msg.k
        self.K = (k[0], k[4], k[2], k[5])

    # ------------------------------------------------------------------ frame
    def _points_image(self, geo_msg, h, w):
        """-> (Hg, Wg, 3) points in the sensor frame aligned with the image, and the sensor frame id."""
        if self.geom == "pointcloud":
            xyz = cloud_xyz(geo_msg)
            if geo_msg.height == 1:
                if geo_msg.width != h * w:
                    raise ValueError(f"unorganised cloud ({geo_msg.width} points) for a {w}x{h} image")
                xyz = xyz.reshape(h, w, 3)
            return xyz, geo_msg.header.frame_id
        if self.K is None:
            raise ValueError("no camera_info yet")
        raw = self.bridge.imgmsg_to_cv2(geo_msg)
        d = raw.astype(np.float32) * (1.0 if raw.dtype == np.float32 else self.depth_scale)   # float32 = metres
        fx, fy, cx, cy = self.K
        v, u = np.indices(d.shape)
        xyz = np.dstack([(u - cx) * d / fx, (v - cy) * d / fy, d]).astype(np.float32)
        xyz[(d <= 0.05) | ~np.isfinite(d)] = np.nan
        return xyz, geo_msg.header.frame_id

    def _empty_msg(self, stamp):
        m = SemanticGrid()
        m.header.stamp = stamp
        m.header.frame_id = self.robot_frame
        m.resolution = float(self.field.res)
        m.width = m.height = self.field.n
        m.origin = Pose()
        m.origin.position.x = m.origin.position.y = float(self.field.origin)
        m.origin.orientation.w = 1.0
        return m

    def _on_frame(self, rgb_msg, geo_msg):
        t0 = time.perf_counter()
        stamp = rgb_msg.header.stamp
        img = (self.bridge.compressed_imgmsg_to_cv2(rgb_msg, "bgr8") if self.rgb_compressed
               else self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8"))
        t1 = time.perf_counter()
        res = self.model.predict(img, imgsz=self.imgsz, conf=self.conf, device=self.device, half=self.half,
                                 verbose=False, retina_masks=True)[0]
        t2 = time.perf_counter()
        S = self.field.empty()
        n_used = 0
        if res.masks is not None and len(res.boxes):
            keep = []
            for i, (c, s) in enumerate(zip(res.boxes.cls.int().tolist(), res.boxes.conf.tolist())):
                name = res.names[c]
                if s >= self.thr.get(name, 1.1) and self.nav_of.get(name):
                    keep.append((i, self.nav_of[name]))
            if keep:
                try:
                    xyz, sensor_frame = self._points_image(geo_msg, img.shape[0], img.shape[1])
                    R, t = self._tf(sensor_frame, stamp)
                except (ValueError, TransformException) as e:
                    self.get_logger().warn(f"frame skipped: {e}", throttle_duration_sec=5.0)
                    xyz = None
                if xyz is not None:
                    masks = res.masks.data.cpu().numpy() > 0.5          # (N, H_img, W_img), retina masks
                    Hg, Wg = xyz.shape[:2]
                    if masks.shape[1:] != (Hg, Wg):                     # point cloud at another resolution
                        vi = (np.arange(Hg) * masks.shape[1] / Hg).astype(int)
                        ui = (np.arange(Wg) * masks.shape[2] / Wg).astype(int)
                    else:
                        vi = ui = None
                    cam_xy = (float(t[0]), float(t[1]))
                    for i, nav in keep:
                        m = masks[i] if vi is None else masks[i][np.ix_(vi, ui)]
                        pts = xyz[m]
                        pts = pts[np.isfinite(pts).all(1)]
                        if len(pts) > self.max_pts:
                            pts = pts[np.linspace(0, len(pts) - 1, self.max_pts).astype(int)]
                        if not len(pts):
                            continue
                        pts = pts[np.linalg.norm(pts, axis=1) <= self.max_range]
                        pb = pts @ R.T + t
                        if self.field.add_instance(S, nav, pb, cam_xy):
                            n_used += 1
        t3 = time.perf_counter()
        msg = self._empty_msg(stamp)
        msg.costs = S.ravel().tolist()                 # [gy, gx] row-major -> index gy * width + gx
        self.grid_pub.publish(msg)
        t4 = time.perf_counter()
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-6
        tm = np.array([t1 - t0, t2 - t1, t3 - t2, t4 - t0, 0.0]) * 1e3
        tm[4] = age
        self.timing_pub.publish(Float32MultiArray(data=tm.astype(np.float32).tolist()))
        if self.debug_pub is not None and self.n_frames % 3 == 0:
            dbg = self.bridge.cv2_to_imgmsg(res.plot(), "bgr8")
            dbg.header = rgb_msg.header
            self.debug_pub.publish(dbg)
        self.n_frames += 1
        self.t_acc += tm
        if self.n_frames % 50 == 0:
            a = self.t_acc / 50
            self.get_logger().info(f"mean of 50 frames [ms]: decode {a[0]:.1f} detector {a[1]:.1f} field {a[2]:.1f} "
                                   f"total {a[3]:.1f} age {a[4]:.1f} | instances in the field (last) {n_used} | "
                                   f"TF fallbacks {self.n_tf_fallback}")
            self.t_acc[:] = 0

    def _tf(self, sensor_frame, stamp):
        try:
            tr = self.tf_buffer.lookup_transform(self.robot_frame, sensor_frame, Time.from_msg(stamp), self.tf_timeout)
        except TransformException:
            self.n_tf_fallback += 1
            tr = self.tf_buffer.lookup_transform(self.robot_frame, sensor_frame, Time())
        q, p = tr.transform.rotation, tr.transform.translation
        return quat_to_R(q), np.array([p.x, p.y, p.z])


def main(args=None):
    rclpy.init(args=args)
    node = AsalpPerception()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
