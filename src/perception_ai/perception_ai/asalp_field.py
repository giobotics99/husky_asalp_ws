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

Grid layout = what nav2_custom_plugins/CustomCritic reads: costs[gy * width + gx], gx along +x (forward),
gy along +y (left), origin = (-size/2, -size/2) in the robot frame, row-major.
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
        self.z_lo = float(z_min)
        self.z_hi = float(robot_height) + float(z_margin)
        self.band_step = float(band_step)
        self.band_max = int(band_max_cells)
        self.fwd_pct = float(forward_percentile)
        self.min_pts = int(min_points)

    # ------------------------------------------------------------------ helpers
    def empty(self):
        return np.zeros((self.n, self.n), np.float32)   # [gy, gx]

    def _to_px(self, x, y):
        return (np.floor((np.asarray(x) - self.origin) / self.res).astype(np.int32),
                np.floor((np.asarray(y) - self.origin) / self.res).astype(np.int32))

    def _stamp(self, S, cx, cy, radius, w):
        """Discs of `radius` centred at (cx[k], cy[k]) (robot frame, m), weight w, merged into S by maximum.
        Exact cell-centre rule, all discs in one vectorised step."""
        cx = np.atleast_1d(np.asarray(cx, float)); cy = np.atleast_1d(np.asarray(cy, float))
        rc = int(math.ceil(radius / self.res)) + 1
        off = np.arange(-rc, rc + 1)
        ox, oy = np.meshgrid(off, off, indexing="xy")
        ox, oy = ox.ravel()[None, :], oy.ravel()[None, :]
        gx0 = np.floor((cx - self.origin) / self.res).astype(np.int64)[:, None]
        gy0 = np.floor((cy - self.origin) / self.res).astype(np.int64)[:, None]
        gx, gy = gx0 + ox, gy0 + oy
        px = self.origin + (gx + 0.5) * self.res
        py = self.origin + (gy + 0.5) * self.res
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
