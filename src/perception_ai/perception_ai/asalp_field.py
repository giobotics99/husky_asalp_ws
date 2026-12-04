"""A-SALP semantic field (no ROS): from instance masks + 3D points to the robot-centred cost grid read by the critic.

Same model as the paper and as beap_prep/beap/semantic_field.py (the code behind Table 2):
  * height filter: only points with z in [z_min, robot_height + z_margin] (base frame, z up from the floor) count;
  * DISC classes (rule C): front point p = (10th percentile of the forward coordinate, median of the lateral one) of
    the in-volume points; disc centred h_n beyond p along the line of sight from the camera, radius r_n + h_n, so
    the clearance r_n is kept in front of the visible surface and the hidden depth of the object is covered;
  * BAND classes (floor hazards): in-volume points thinned on a `band_step` grid (one cell per occupied
    band_step x band_step square, at most `band_max_cells`), a disc of radius r_n on every cell -> band of width 2 r_n;
  * instances merged by element-wise maximum, weight w_n of the navigation class.
Rasterised in one vectorised NumPy operation per instance (all discs of a band at once), with the same rule as
beap: a cell is covered if the distance from its centre to a disc centre is <= the radius.

Grid layout = what nav2_custom_plugins/CustomCritic reads: costs[gy * width + gx], row-major, gx along +x and gy
along +y of the GRID frame, origin = lower-left corner of the grid in that frame.
  * grid frame = robot frame (default): origin (-size/2, -size/2), the grid turns with the robot;
  * grid frame = odom (set_grid_pose): every footprint is still computed in the ROBOT frame (height filter, rule C,
    bands: same field), only the disc centres are moved to odom with the robot pose at the image stamp. Discs are
    circles, so the field is the same up to the cell rounding; the grid axes stay fixed in the world (like the
    rolling local costmap) and the origin follows the robot, snapped to the cell size.
"""
from __future__ import annotations

import math

import numpy as np


class NavClasses:
    """Frozen navigation classes (Table nav classes of the paper): weight, clearance, half depth, footprint."""

    def __init__(self, cfg: dict):
        self.w, self.r, self.h, self.fp = {}, {}, {}, {}
        for name, v in cfg.items():
            self.w[name] = float(v["w"])
            self.r[name] = float(v["r"])
            self.h[name] = float(v.get("half_depth", 0.0))
            self.fp[name] = v.get("footprint", "disc")

    def __contains__(self, nav):
        return nav in self.w


class FieldBuilder:
    def __init__(self, nav: NavClasses, resolution=0.05, size_m=6.0, robot_height=0.80, z_min=-0.15,
                 z_margin=0.10, band_step=0.10, band_max_cells=300, forward_percentile=10.0, min_points=20):
        self.nav = nav
        self.res = float(resolution)
        self.n = int(round(size_m / self.res))
        self.origin = -self.n * self.res / 2.0          # same value for x and y (square grid centred on the robot)
        self.set_grid_pose()
        self.z_lo = float(z_min)
        self.z_hi = float(robot_height) + float(z_margin)
        self.band_step = float(band_step)
        self.band_max = int(band_max_cells)
        self.fwd_pct = float(forward_percentile)
        self.min_pts = int(min_points)

    # ------------------------------------------------------------------ helpers
    def set_grid_pose(self, x=0.0, y=0.0, yaw=0.0):
        """Pose of the robot in the grid frame at the image stamp (identity = grid in the robot frame).
        Returns the grid origin (ox, oy): robot-centred, snapped to the cell size so that cells do not shift
        between frames."""
        self._c, self._s, self._tx, self._ty = math.cos(yaw), math.sin(yaw), float(x), float(y)
        if x == 0.0 and y == 0.0 and yaw == 0.0:
            self.ox = self.oy = self.origin
        else:
            self.ox = math.floor((x + self.origin) / self.res) * self.res
            self.oy = math.floor((y + self.origin) / self.res) * self.res
        return self.ox, self.oy

    def empty(self):
        return np.zeros((self.n, self.n), np.float32)   # [gy, gx]

    def _to_px(self, x, y):
        """Robot frame (m) -> grid cells."""
        x, y = np.asarray(x, float), np.asarray(y, float)
        X = self._c * x - self._s * y + self._tx
        Y = self._s * x + self._c * y + self._ty
        return (np.floor((X - self.ox) / self.res).astype(np.int32),
                np.floor((Y - self.oy) / self.res).astype(np.int32))

    def _stamp(self, S, cx, cy, radius, w):
        """Discs of `radius` centred at (cx[k], cy[k]) (robot frame, m), weight w, merged into S by maximum.
        Exact cell-centre rule, all discs in one vectorised step. Centres are moved to the grid frame first."""
        cx = np.atleast_1d(np.asarray(cx, float)); cy = np.atleast_1d(np.asarray(cy, float))
        cx, cy = self._c * cx - self._s * cy + self._tx, self._s * cx + self._c * cy + self._ty
        rc = int(math.ceil(radius / self.res)) + 1
        off = np.arange(-rc, rc + 1)
        ox, oy = np.meshgrid(off, off, indexing="xy")
        ox, oy = ox.ravel()[None, :], oy.ravel()[None, :]
        gx0 = np.floor((cx - self.ox) / self.res).astype(np.int64)[:, None]
        gy0 = np.floor((cy - self.oy) / self.res).astype(np.int64)[:, None]
        gx, gy = gx0 + ox, gy0 + oy
        px = self.ox + (gx + 0.5) * self.res
        py = self.oy + (gy + 0.5) * self.res
        keep = ((px - cx[:, None]) ** 2 + (py - cy[:, None]) ** 2 <= radius * radius) & \
            (gx >= 0) & (gx < self.n) & (gy >= 0) & (gy < self.n)
        if not keep.any():
            return False
        gx, gy = gx[keep], gy[keep]
        S[gy, gx] = np.maximum(S[gy, gx], w)
        return True

    def in_volume(self, pts_base):
        """pts_base: (M, 3) in the robot frame (z up from the floor) -> the points the robot can touch."""
        z = pts_base[:, 2]
        keep = np.isfinite(pts_base).all(1) & (z >= self.z_lo) & (z <= self.z_hi)
        return pts_base[keep]

    # ------------------------------------------------------------------ footprints
    def add_instance(self, S, nav, pts_base, cam_xy):
        """Adds one instance to S (in place). pts_base: its 3D points in the robot frame; cam_xy: camera position
        (x, y) in the robot frame, for the line of sight of rule C. Returns 'disc' / 'band' / None (skipped)."""
        if nav not in self.nav:
            return None
        w = self.nav.w[nav]
        if w <= 0:
            return None
        P = self.in_volume(pts_base)
        if len(P) < self.min_pts:
            return None
        if self.nav.fp[nav] in ("band", "mask"):
            cells = np.unique(np.floor(P[:, :2] / self.band_step).astype(np.int64), axis=0)
            if len(cells) > self.band_max:
                cells = cells[np.linspace(0, len(cells) - 1, self.band_max).astype(int)]
            cx = (cells[:, 0] + 0.5) * self.band_step
            cy = (cells[:, 1] + 0.5) * self.band_step
            if not self._stamp(S, cx, cy, self.nav.r[nav], w):
                return None
            return "band"
        # disc, rule C
        fx = float(np.percentile(P[:, 0], self.fwd_pct))
        fy = float(np.median(P[:, 1]))
        h = self.nav.h[nav]
        dx, dy = fx - cam_xy[0], fy - cam_xy[1]
        d = math.hypot(dx, dy)
        if h > 0 and d > 1e-6:
            fx, fy = fx + h * dx / d, fy + h * dy / d
        if not self._stamp(S, fx, fy, self.nav.r[nav] + h, w):
            return None
        return "disc"


class GridMemory:
    """Short-term memory of the field (OFF by default, memory_s = 0): the per-frame field of the paper plus a
    persistence of `hold_s` seconds for the cells of STATIC classes.

    Why: the front camera sees the floor only from ~1 m in front of the bumper (measured 2026-12-04 with the orange
    cable), while the DWB critic scores poses within ~0.7 m of the robot centre (sim_time 2.8 s at 0.25 m/s). With a
    per-frame field a floor hazard leaves the field before the controller reaches it, so the critic never sees it.

    How: only in a world-fixed grid frame (odom), where a cell is a fixed place on the floor. Every cell stamped by a
    static class in this frame is stored with its weight and the image stamp; at each frame the stored cells younger
    than `hold_s` are merged into the field by maximum (same rule as the instances), older ones are dropped. A cell
    seen again is refreshed. Persons (and other moving classes) are never stored: they stay per-frame, no ghosts.
    Cells are keyed by their absolute index (origin / resolution + cell), so they do not move when the grid origin
    follows the robot (the origin is snapped to the cell size by FieldBuilder.set_grid_pose)."""

    def __init__(self, resolution, hold_s):
        self.res = float(resolution)
        self.hold = float(hold_s)
        self.cells = {}          # (ix, iy) absolute cell -> (weight, stamp [s])
        self.t_last = None

    def update(self, Ss, ox, oy, t):
        """Ss: [gy, gx] field of the static classes of this frame, grid origin (ox, oy), image stamp t [s]."""
        if self.t_last is not None and t < self.t_last - 1.0:   # clock jumped back (bag replay, restart): forget
            self.cells.clear()
        self.t_last = t
        gy, gx = np.nonzero(Ss)
        if len(gx):
            bx, by = int(round(ox / self.res)), int(round(oy / self.res))
            for ix, iy, w in zip((gx + bx).tolist(), (gy + by).tolist(), Ss[gy, gx].tolist()):
                self.cells[(ix, iy)] = (w, t)
        self.cells = {k: v for k, v in self.cells.items() if t - v[1] <= self.hold}

    def paint(self, S, ox, oy):
        """Merges the remembered cells into S (in place, element-wise maximum). Returns how many fall in the grid."""
        if not self.cells:
            return 0
        n = S.shape[0]
        bx, by = int(round(ox / self.res)), int(round(oy / self.res))
        k = np.array(list(self.cells.keys()), np.int64)
        w = np.array([v[0] for v in self.cells.values()], np.float32)
        gx, gy = k[:, 0] - bx, k[:, 1] - by
        inside = (gx >= 0) & (gx < n) & (gy >= 0) & (gy < n)
        gx, gy, w = gx[inside], gy[inside], w[inside]
        S[gy, gx] = np.maximum(S[gy, gx], w)
        return int(inside.sum())


def load_site_vocabulary(path):
    """site_vocabulary_<site>.yaml exported by the viewer -> list of class dicts (name, prompt, mode, threshold, nav,
    visual_embedding path or None)."""
    import os
    import yaml
    voc = yaml.safe_load(open(path))
    base = os.path.dirname(os.path.abspath(path))
    out = []
    for c in voc["classes"]:
        ve = c.get("visual_embedding")
        out.append({"name": c["name"], "prompt": c.get("prompt", c["name"]), "mode": c.get("mode", "text"),
                    "threshold": float(c.get("threshold", 0.0)), "nav": c.get("nav"),
                    "visual_embedding": os.path.join(base, ve) if ve else None})
    return voc, out


def set_vocabulary(model, classes):
    """Same embedding as beap_prep/scripts/run_inference.py (site_vocab arm): text pe, visual pe, or their
    L2-normalised sum (fused). After this the YOLOE model runs as a closed-set segmenter of the site classes."""
    import torch
    names = [c["name"] for c in classes]
    tpe = model.get_text_pe([c["prompt"] for c in classes])
    parts = []
    for j, c in enumerate(classes):
        if c["mode"] in ("visual", "fused") and c["visual_embedding"]:
            v = torch.from_numpy(np.load(c["visual_embedding"])).to(tpe.device, tpe.dtype).reshape(1, 1, -1)
            e = v if c["mode"] == "visual" else torch.nn.functional.normalize(tpe[:, j:j + 1] + v, dim=-1)
        else:
            e = tpe[:, j:j + 1]
        parts.append(e)
    model.set_classes(names, torch.cat(parts, 1))
    model.predictor = None
    return names
