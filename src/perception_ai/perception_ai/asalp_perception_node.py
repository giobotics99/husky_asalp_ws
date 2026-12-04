#!/usr/bin/env python3
"""A-SALP perception node (ROS 2 Jazzy, Husky A300).

At every RGB + point-cloud pair from the front OAK-D:
  1. detector: YOLOE with the SITE VOCABULARY exported by the viewer (operator words, visual examples, per-class
     thresholds, navigation classes) -- `mode: asalp`; or a closed-set YOLO-seg with COCO labels mapped to the
     navigation classes -- `mode: closed` (baseline of Table 3). A TensorRT .engine exported with
     tools/export_engine.py (vocabulary baked in) is loaded the same way;
  2. instance masks (at image resolution) -> points of the point cloud: with `project_to_rgb` every cloud point is
     moved to the RGB optical frame (static TF) and projected with the RGB calibration (K + distortion), and the
     mask selects the points that fall inside it (the A300 cloud is in the right mono frame, 320x200 16:10, the
     RGB image is 1344x1008 4:3); otherwise the organised cloud (or the aligned depth image) is assumed pixel-aligned
     with the image. Points -> robot frame with the TF AT THE IMAGE STAMP;
  3. semantic field exactly as in the paper (perception_ai/asalp_field.py): height filter, disc (rule C) or band
     footprint, weight of the navigation class, max merge;
  4. publishes salp_msgs/SemanticGrid (image stamp, costs[gy * width + gx]) for the SemanticCritic, in
     `grid_frame`: the robot frame (grid turning with the robot) or odom (axes fixed in the world, origin following
     the robot, like the rolling local costmap; the field itself is still computed in the robot frame). The
     critic reads header.frame_id and moves the trajectories into it, so it works with both;
     and perception/timing = [decode, detector, field, total, age] in ms (age = publish time - image stamp).
"""
import math
import os
import time

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from nav_msgs.msg import OccupancyGrid
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from salp_msgs.msg import SemanticGrid
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener

from perception_ai.asalp_field import FieldBuilder, GridMemory, NavClasses, load_site_vocabulary, set_vocabulary
from perception_ai.projection import Projector, calib_from_msg, cloud_xyz, subscribe_calibration, tf_to_Rt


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
        P("project_to_rgb", False)            # project the cloud into the RGB image (cloud not pixel-aligned)
        P("rgb_calibration_topic", "/a300_00062/oak_d_pro_w_front/image_color/calibration")
        P("use_distortion", True)             # the RGB image is not rectified
        P("depth_scale", 0.001)               # depth image units -> m (uint16 mm)
        P("robot_frame", "base_footprint")    # z = 0 on the floor: required by the height filter
        P("grid_frame", "")                   # '' = robot_frame; 'odom' = grid fixed in the world (see asalp_field)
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
        # robot body in robot_frame [x_min, x_max, y_min, y_max] (A300 footprint +5 cm): points inside are the
        # robot itself (bumper, wheels, arch seen by the camera) and never go into the grid
        P("self_box", [-0.545, 0.545, -0.40, 0.40])
        P("sync_slop", 0.05)
        P("sensor_qos", False)
        P("tf_timeout", 0.05)
        P("publish_debug_image", False)
        P("publish_grid_viz", True)           # copy of the grid as nav_msgs/OccupancyGrid, to see it in rviz
        # short-term memory of the field (asalp_field.GridMemory): 0 = per-frame field of the paper (default);
        # > 0 = cells of the static classes below persist for memory_s seconds (needs grid_frame odom)
        P("memory_s", 0.0)
        P("memory_classes", ["floor_hazard", "heavy_obstacle", "furniture", "generic_obstacle", "natural_obstacle",
                             "static_structure"])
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
        self.self_box = [float(v) for v in g("self_box")]
        self.robot_frame = g("robot_frame")
        self.grid_frame = g("grid_frame") or self.robot_frame
        self.memory = None
        if float(g("memory_s")) > 0.0:
            if self.grid_frame == self.robot_frame:
                self.get_logger().warn("memory_s > 0 needs a world-fixed grid_frame (odom): memory OFF")
            else:
                self.memory = GridMemory(g("grid_resolution"), float(g("memory_s")))
        self.mem_classes = set(g("memory_classes"))
        self.tf_timeout = Duration(seconds=float(g("tf_timeout")))
        self.imgsz = int(g("imgsz"))
        self._load_model(g("model"), g("device"), g("site_vocabulary"), g("closed_class_map"), g("closed_threshold"))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.grid_pub = self.create_publisher(SemanticGrid, g("grid_topic"), 10)
        self.timing_pub = self.create_publisher(Float32MultiArray, "/perception/timing", 10)
        # debug image as JPEG at half resolution (raw 1344x1008 = 4 MB does not get through to the NUC):
        # in rviz, Image display, topic /perception/segmented_image, transport hint "compressed"
        self.debug_pub = (self.create_publisher(CompressedImage, "/perception/segmented_image/compressed", 2)
                          if g("publish_debug_image") else None)
        self.viz_pub = (self.create_publisher(OccupancyGrid, g("grid_topic") + "_viz", 2)
                        if g("publish_grid_viz") else None)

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
        self.project = self.geom == "pointcloud" and bool(g("project_to_rgb"))
        self.use_distortion = bool(g("use_distortion"))
        self.calib, self.projector, self.R_rgb = None, None, None
        if self.project:
            topic = g("rgb_calibration_topic")
            self._calib_timer = self.create_timer(
                1.0, lambda: subscribe_calibration(self, topic, self._on_calib) and self._calib_timer.cancel())
        self.n_frames, self.n_tf_fallback, self.t_acc = 0, 0, np.zeros(5)
        self.n_grid_latest = 0
        self.n_mem = 0
        self.get_logger().info(f"semantic grid in frame {self.grid_frame} | memory " + (
            f"{self.memory.hold:g} s for {sorted(self.mem_classes)}" if self.memory else "OFF (per-frame field)"))
        self.get_logger().info(f"A-SALP perception ready: mode={self.mode} model={g('model')} classes={len(self.thr)} "
                               f"rgb={g('rgb_topic')} geometry={self.geom}{' projected to rgb' if self.project else ''} "
                               f"frame={self.robot_frame} "
                               f"grid={self.field.n}x{self.field.n}@{self.field.res} m")

    # ------------------------------------------------------------------ model
    def _load_model(self, path, device, vocab_file, closed_map, closed_thr):
        import torch
        from ultralytics import YOLO, YOLOE
        self.device = device or ("cuda:0" if torch.cuda.is_available() else "cpu")
        self.half = self.device.startswith("cuda")
        if self.device.startswith("cuda"):
            self.get_logger().info(f"detector on GPU {torch.cuda.get_device_name(0)} (fp16), torch {torch.__version__}")
        else:
            try:
                torch.cuda.init()
                why = "torch sees no CUDA device"
            except Exception as e:      # the real reason (driver too old, no /dev/nvidia*, CPU-only wheel, ...)
                why = str(e).splitlines()[0]
            self.get_logger().warn(f"detector on CPU: {why} | torch {torch.__version__} built for CUDA "
                                   f"{torch.version.cuda} (run tools/check_gpu.sh)")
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
                if self.half:
                    # YOLOE .pt with a site vocabulary in fp16 crashes in ultralytics 8.4.22 at the first detection
                    # (process_mask_native: Half mask coefficients x float protos) -> run it in fp32
                    self.half = False
                    self.get_logger().info("YOLOE with site vocabulary: detector in fp32 (fp16 mask bug)")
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

    def _on_calib(self, msg):
        c = calib_from_msg(msg)
        if self.calib is None:
            self.get_logger().info(f"RGB calibration: frame {c['frame']} {c['w']}x{c['h']} {c['model']} "
                                   f"fx {c['K'][0, 0]:.1f} fy {c['K'][1, 1]:.1f} cx {c['K'][0, 2]:.1f} "
                                   f"cy {c['K'][1, 2]:.1f} distortion {'on' if self.use_distortion else 'off'}")
        self.calib = c

    def _cloud_in_rgb(self, geo_msg, rgb_frame, h, w):
        """-> P (N, 3) valid cloud points in the sensor frame, and u, v pixels of the RGB image they fall on."""
        if self.calib is None:
            raise ValueError("no RGB calibration yet")
        if self.projector is None or (self.projector.w, self.projector.h) != (w, h):
            self.projector = Projector(self.calib, w, h, self.use_distortion)
            if self.projector.aspect_warning:
                self.get_logger().warn(f"RGB calibration {self.calib['w']}x{self.calib['h']} has another aspect "
                                       f"ratio than the image {w}x{h}: projection may be wrong")
        P = cloud_xyz(geo_msg).reshape(-1, 3)
        P = P[np.isfinite(P).all(1)]
        P = P[np.linalg.norm(P, axis=1) <= self.max_range]
        if self.R_rgb is None:                    # camera -> camera is static
            tr = self.tf_buffer.lookup_transform(rgb_frame, geo_msg.header.frame_id, Time(), self.tf_timeout)
            self.R_rgb = tf_to_Rt(tr)
        R, t = self.R_rgb
        u, v, ok = self.projector.project(P @ R.T + t)
        return P[ok], u[ok], v[ok]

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
        m.header.frame_id = self.grid_frame
        m.resolution = float(self.field.res)
        m.width = m.height = self.field.n
        m.origin = Pose()
        m.origin.position.x, m.origin.position.y = float(self.field.ox), float(self.field.oy)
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
        if self.grid_frame != self.robot_frame:     # robot pose in the grid frame at the image stamp
            try:
                Rg, tg = self._grid_pose(stamp)
            except TransformException as e:
                self.get_logger().warn(f"no {self.grid_frame} <- {self.robot_frame} TF, frame skipped: {e}",
                                       throttle_duration_sec=5.0)
                return
            self.field.set_grid_pose(tg[0], tg[1], math.atan2(Rg[1, 0], Rg[0, 0]))
        S = self.field.empty()
        Ss = self.field.empty() if self.memory is not None else S   # static classes of this frame (memory)
        n_used = 0
        if res.masks is not None and len(res.boxes):
            keep = []
            for i, (c, s) in enumerate(zip(res.boxes.cls.int().tolist(), res.boxes.conf.tolist())):
                name = res.names[c]
                if s >= self.thr.get(name, 1.1) and self.nav_of.get(name):
                    keep.append((i, self.nav_of[name]))
            if keep:
                try:
                    if self.project:
                        Pc, pu, pv = self._cloud_in_rgb(geo_msg, rgb_msg.header.frame_id or self.calib["frame"],
                                                        img.shape[0], img.shape[1])
                        xyz, sensor_frame = Pc, geo_msg.header.frame_id
                    else:
                        xyz, sensor_frame = self._points_image(geo_msg, img.shape[0], img.shape[1])
                    R, t = self._tf(sensor_frame, stamp)
                except (ValueError, TransformException) as e:
                    self.get_logger().warn(f"frame skipped: {e}", throttle_duration_sec=5.0)
                    xyz = None
                if xyz is not None:
                    masks = res.masks.data.cpu().numpy() > 0.5          # (N, H_img, W_img), retina masks
                    vi = ui = None
                    if not self.project:
                        Hg, Wg = xyz.shape[:2]
                        if masks.shape[1:] != (Hg, Wg):                 # point cloud at another resolution
                            vi = (np.arange(Hg) * masks.shape[1] / Hg).astype(int)
                            ui = (np.arange(Wg) * masks.shape[2] / Wg).astype(int)
                    elif masks.shape[1:] != img.shape[:2]:              # masks not at image resolution
                        pv = (pv * masks.shape[1] / img.shape[0]).astype(int)
                        pu = (pu * masks.shape[2] / img.shape[1]).astype(int)
                    cam_xy = (float(t[0]), float(t[1]))
                    for i, nav in keep:
                        if self.project:
                            pts = xyz[masks[i][pv, pu]]
                        else:
                            m = masks[i] if vi is None else masks[i][np.ix_(vi, ui)]
                            pts = xyz[m]
                            pts = pts[np.isfinite(pts).all(1)]
                        if len(pts) > self.max_pts:
                            pts = pts[np.linspace(0, len(pts) - 1, self.max_pts).astype(int)]
                        if not len(pts):
                            continue
                        pts = pts[np.linalg.norm(pts, axis=1) <= self.max_range]
                        pb = pts @ R.T + t
                        x0, x1, y0, y1 = self.self_box
                        pb = pb[~((pb[:, 0] >= x0) & (pb[:, 0] <= x1) & (pb[:, 1] >= y0) & (pb[:, 1] <= y1))]
                        if self.field.add_instance(Ss if nav in self.mem_classes else S, nav, pb, cam_xy):
                            n_used += 1
        if self.memory is not None:                     # per-frame field + remembered static cells
            np.maximum(S, Ss, out=S)
            self.memory.update(Ss, self.field.ox, self.field.oy, Time.from_msg(stamp).nanoseconds * 1e-9)
            self.n_mem = self.memory.paint(S, self.field.ox, self.field.oy)
        t3 = time.perf_counter()
        msg = self._empty_msg(stamp)
        msg.costs = S.ravel().tolist()                 # [gy, gx] row-major -> index gy * width + gx
        self.grid_pub.publish(msg)
        if self.viz_pub is not None:
            v = OccupancyGrid()
            v.header = msg.header
            v.info.map_load_time = stamp
            v.info.resolution = msg.resolution
            v.info.width, v.info.height = msg.width, msg.height
            v.info.origin = msg.origin
            v.data = np.clip(S, 0, 100).astype(np.int8).ravel().tolist()
            self.viz_pub.publish(v)
        t4 = time.perf_counter()
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-6
        tm = np.array([t1 - t0, t2 - t1, t3 - t2, t4 - t0, 0.0]) * 1e3
        tm[4] = age
        self.timing_pub.publish(Float32MultiArray(data=tm.astype(np.float32).tolist()))
        if self.debug_pub is not None and self.n_frames % 3 == 0:
            plot = res.plot()
            plot = cv2.resize(plot, (plot.shape[1] // 2, plot.shape[0] // 2), interpolation=cv2.INTER_AREA)
            dbg = CompressedImage()
            dbg.header = rgb_msg.header
            dbg.format = "jpeg"
            dbg.data = cv2.imencode(".jpg", plot, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
            self.debug_pub.publish(dbg)
        self.n_frames += 1
        self.t_acc += tm
        if self.n_frames % 50 == 0:
            a = self.t_acc / 50
            self.get_logger().info(f"mean of 50 frames [ms]: decode {a[0]:.1f} detector {a[1]:.1f} field {a[2]:.1f} "
                                   f"total {a[3]:.1f} age {a[4]:.1f} | instances in the field (last) {n_used} | "
                                   f"TF fallbacks {self.n_tf_fallback} | grid pose with latest odom TF "
                                   f"{self.n_grid_latest}"
                                   + (f" | memory {self.memory.hold:g} s: {self.n_mem} cells" if self.memory else ""))
            self.t_acc[:] = 0

    def _grid_pose(self, stamp):
        """Robot pose in the grid frame (odom) at the image stamp, WITHOUT waiting: the image stamp is often a few
        ms newer than the last odom TF (EKF at 50 Hz), and waiting tf_timeout on every frame adds latency. If the
        stamp is not in the buffer yet, the latest odom TF is used (error = robot motion in those few ms)."""
        t = Time.from_msg(stamp)
        if self.tf_buffer.can_transform(self.grid_frame, self.robot_frame, t):
            tr = self.tf_buffer.lookup_transform(self.grid_frame, self.robot_frame, t)
        else:
            self.n_grid_latest += 1
            tr = self.tf_buffer.lookup_transform(self.grid_frame, self.robot_frame, Time())
        return tf_to_Rt(tr)

    def _tf(self, sensor_frame, stamp, target=None):
        target = target or self.robot_frame
        try:
            tr = self.tf_buffer.lookup_transform(target, sensor_frame, Time.from_msg(stamp), self.tf_timeout)
        except TransformException:
            self.n_tf_fallback += 1
            tr = self.tf_buffer.lookup_transform(target, sensor_frame, Time())
        return tf_to_Rt(tr)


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
