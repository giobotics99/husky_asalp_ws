"""Point cloud -> RGB image projection (the OAK-D cloud is in the right mono frame, not in the RGB frame).

The front OAK-D Pro W publishes the RGB image at 1344x1008 (4:3) and the organised cloud at 320x200 (16:10) in
`oak_d_pro_w_front_right_optical`: different camera, lens and aspect ratio, so pixel (u, v) of the image is NOT
pixel (u * 320/1344, v * 200/1008) of the cloud. Every cloud point is moved to the RGB optical frame with the TF and
projected with the RGB calibration; a mask then selects the points that fall inside it.

The calibration topic type is detected from the graph (sensor_msgs/CameraInfo or foxglove_msgs/CameraCalibration,
fields k/K, d/D, distortion_model, width, height).
"""
import cv2
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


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


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_to_Rt(tr):
    q, p = tr.transform.rotation, tr.transform.translation
    return quat_to_R(q), np.array([p.x, p.y, p.z])


def calib_from_msg(m):
    """CameraInfo or foxglove CameraCalibration -> dict(K, D, model, w, h, frame)."""
    def get(*names):
        for n in names:
            if hasattr(m, n):
                return getattr(m, n)
        raise ValueError(f"calibration message without {names}")
    frame = m.header.frame_id if hasattr(m, "header") else getattr(m, "frame_id", "")
    return dict(K=np.array(get("k", "K"), float).reshape(3, 3), D=np.array(get("d", "D"), float),
                model=str(get("distortion_model")), w=int(m.width), h=int(m.height), frame=frame)


def subscribe_calibration(node, topic, callback):
    """Subscribe to `topic` with the type and durability its publisher uses. Returns False if not on the graph yet."""
    from rosidl_runtime_py.utilities import get_message
    types = dict(node.get_topic_names_and_types()).get(topic)
    if not types:
        return False
    pubs = node.get_publishers_info_by_topic(topic)
    durable = any(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in pubs)
    reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in pubs) if pubs else True
    qos = QoSProfile(depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL if durable else DurabilityPolicy.VOLATILE,
                     reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(get_message(types[0]), topic, callback, qos)
    node.get_logger().info(f"RGB calibration: subscribed to {topic} [{types[0]}]")
    return True


_CV_D_LEN = (4, 5, 8, 12, 14)


class Projector:
    """Projects points given in the RGB optical frame onto an image of size (w, h)."""

    def __init__(self, calib, w, h, use_distortion=True):
        K = calib["K"].copy()
        sx, sy = w / calib["w"], h / calib["h"]
        self.aspect_warning = abs(sx - sy) > 0.01 * max(sx, sy)   # calibration of a crop, not of this image
        K[0, :] *= sx
        K[1, :] *= sy
        self.K, self.w, self.h = K, w, h
        D = calib["D"] if use_distortion else np.zeros(0)
        self.fisheye = calib["model"].lower() in ("equidistant", "fisheye", "kannala_brandt")
        if self.fisheye:
            self.D = np.zeros(4) if not len(D) else np.pad(D[:4], (0, max(0, 4 - len(D))))
        elif len(D) and np.any(D):
            n = next(k for k in _CV_D_LEN if k >= min(len(D), 14))
            self.D = np.pad(D[:14], (0, n - min(len(D), 14)))
        else:
            self.D = None
        # field of view in normalised coordinates: distortion polynomials fold back outside it
        border = np.array([[u, v] for u in np.linspace(0, w - 1, 9) for v in (0, h - 1)] +
                          [[u, v] for u in (0, w - 1) for v in np.linspace(0, h - 1, 9)], np.float64)
        n = self._undistort(border)
        self.lim = np.abs(n).max(0) * 1.05

    def _undistort(self, px):
        p = px.reshape(-1, 1, 2)
        if self.fisheye:
            return cv2.fisheye.undistortPoints(p, self.K, self.D).reshape(-1, 2)
        return cv2.undistortPoints(p, self.K, self.D).reshape(-1, 2)

    def project(self, P):
        """P (N, 3) in the RGB optical frame -> u, v (int arrays) and ok (bool mask of P inside the image)."""
        z = P[:, 2]
        ok = z > 0.05
        x = np.where(ok, P[:, 0] / np.where(ok, z, 1), 0)
        y = np.where(ok, P[:, 1] / np.where(ok, z, 1), 0)
        ok &= (np.abs(x) <= self.lim[0]) & (np.abs(y) <= self.lim[1])
        uv = np.zeros((len(P), 2))
        if ok.any():
            q = P[ok].astype(np.float64).reshape(-1, 1, 3)
            r = t = np.zeros(3)
            if self.fisheye:
                uv[ok] = cv2.fisheye.projectPoints(q, r, t, self.K, self.D)[0].reshape(-1, 2)
            elif self.D is not None:
                uv[ok] = cv2.projectPoints(q, r, t, self.K, self.D)[0].reshape(-1, 2)
            else:
                uv[ok] = (q.reshape(-1, 3) @ self.K.T)[:, :2] / q.reshape(-1, 3)[:, 2:]
        u, v = np.round(uv[:, 0]).astype(int), np.round(uv[:, 1]).astype(int)
        ok &= (u >= 0) & (u < self.w) & (v >= 0) & (v < self.h)
        return u, v, ok
