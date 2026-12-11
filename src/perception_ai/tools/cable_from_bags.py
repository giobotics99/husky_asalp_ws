#!/usr/bin/env python3
"""ESTIMATE the position of a floor hazard (the cable) in the MAP frame from the semantic grids recorded in the
trials, when it was not measured with Publish Point. It is the cable AS THE ROBOT SAW IT (detections, depth,
localisation): an estimate, not a ground truth -> declare it as such in the paper, or measure it on site.

    python3 cable_from_bags.py ~/asalp_data/trials/S1_asalp_11_d --out ~/asalp_data/scenarios/S1_estimated
      -> S1_estimated.yaml   scenario for nav_metrics.py (cable as a point set, cloud: true, estimated: true;
                             no goal: nav_metrics takes the end of the global plan of every run)
         S1_estimated.png    map + how often every cell was in the field (check it by eye!)
    Several bags: ONE ESTIMATE PER BAG (<out>_<bag>.yaml/.png) and the spread between them; --together merges them.

How: every /perception/semantic_grid (odom frame) is moved to the map with the map->odom TF of AMCL at its stamp;
cells with cost >= --min-cost are counted per 5 cm map cell, over the grids taken while the robot MOVED (>= 5 cm or
5 deg since the last counted grid: standing still would count the same cells, memory and false positives
included, again and again). The cable is static, so its
band is hit in many frames; a person walking or a false detection is not -> only cells hit in at least
--min-frac of the frames of the most-hit cell are kept (and at least --min-hits frames). The field draws a BAND of
half width r = 0.20 m around the cable (Table 1): the centre line is what is left after eroding the band by
--erode m. Use --roi xmin xmax ymin ymax (map frame) to keep only the area of the cable if other things
(chairs, boxes) also stayed in the field.
"""
import argparse
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import nav_metrics as nm   # noqa: E402  (bag readers, TF helpers)

RES = 0.05


def accumulate(bags, min_cost, min_move=0.05, min_turn=math.radians(5)):
    """Count, per 5 cm map cell, the grids in which the cell is in the field. A grid is counted only if the robot
    moved >= min_move m or turned >= min_turn since the last counted one: while it stands still (before the goal,
    frozen in front of the cable) the same cells, false positives and memory included, would be counted again and
    again."""
    hits, frames, mp = {}, 0, None
    for b in bags:
        d_mo, d_ob, grids = [], [], []
        with nm.open_reader(b) as r:
            conns = [c for c in r.connections if c.topic in (nm.T_TF, nm.T_GRID, nm.T_MAP)]
            for c, t, raw in r.messages(connections=conns):
                if not r.can_decode(c.msgtype):
                    continue
                m = r.deserialize(raw, c.msgtype)
                if c.topic == nm.T_TF:
                    for tr in m.transforms:
                        p_, ch = nm.strip(tr.header.frame_id), nm.strip(tr.child_frame_id)
                        tt = tr.transform
                        row = (nm.stamp(tr.header), tt.translation.x, tt.translation.y, nm.yaw_of(tt.rotation))
                        if p_ == "map" and ch == "odom":
                            d_mo.append(row)
                        elif p_ == "odom" and ch == "base_link":
                            d_ob.append(row)
                elif c.topic == nm.T_MAP and mp is None:
                    i = m.info
                    mp = (np.array(m.data, dtype=np.int16).reshape(i.height, i.width), i.resolution,
                          i.origin.position.x, i.origin.position.y)
                elif c.topic == nm.T_GRID:
                    S = np.asarray(m.costs, dtype=np.float32).reshape(m.height, m.width)
                    gy, gx = np.nonzero(S >= min_cost)
                    o = m.origin
                    grids.append((nm.stamp(m.header), nm.strip(m.header.frame_id), gx, gy, m.resolution,
                                  o.position.x, o.position.y, nm.yaw_of(o.orientation)))
        mo = np.array(sorted(d_mo)).reshape(-1, 4)
        ob = np.array(sorted(d_ob)).reshape(-1, 4)
        n_b, last = 0, None
        for ts, frame, gx, gy, res, ox, oy, oyaw in grids:
            if len(ob):
                k = min(max(int(np.searchsorted(ob[:, 0], ts)), 0), len(ob) - 1)
                pose = ob[k, 1:4]
                if last is not None and math.hypot(pose[0] - last[0], pose[1] - last[1]) < min_move and \
                        abs(math.remainder(pose[2] - last[2], 2 * math.pi)) < min_turn:
                    continue
                last = pose
            frames += 1
            n_b += 1
            if not len(gx):
                continue
            # cell centres in the grid frame (odom) -> map
            cx, cy = (gx + 0.5) * res, (gy + 0.5) * res
            c0, s0 = math.cos(oyaw), math.sin(oyaw)
            px, py = ox + c0 * cx - s0 * cy, oy + s0 * cx + c0 * cy
            if frame != "map":
                tx, ty, th = nm.map_to_odom_at(mo, ts) if len(mo) else (0.0, 0.0, 0.0)
                c1, s1 = math.cos(th), math.sin(th)
                px, py = tx + c1 * px - s1 * py, ty + s1 * px + c1 * py
            keys = set(zip(np.floor(px / RES).astype(int).tolist(), np.floor(py / RES).astype(int).tolist()))
            for kk in keys:
                hits[kk] = hits.get(kk, 0) + 1
        print(f"  {Path(b).name}: {len(grids)} grids, {n_b} counted (robot moving), map->odom from {len(mo)} TF")
    return hits, frames, mp


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--out", required=True, help="output prefix (writes <out>.yaml and <out>.png)")
    ap.add_argument("--scenario", default="S1")
    ap.add_argument("--min-cost", type=float, default=99.0, help="field cost of the cable class (floor_hazard 100)")
    ap.add_argument("--min-frac", type=float, default=0.5, help="keep cells hit in >= this share of the max")
    ap.add_argument("--min-hits", type=int, default=5)
    ap.add_argument("--together", action="store_true",
                    help="one estimate from all the bags (default: one estimate PER BAG, <out>_<bag>.yaml/.png)")
    ap.add_argument("--erode", type=float, default=0.15, help="m removed from the band edge (r = 0.20 m)")
    ap.add_argument("--roi", type=float, nargs=4, metavar=("XMIN", "XMAX", "YMIN", "YMAX"))
    ap.add_argument("--backend", choices=["auto", "ros", "rosbags"], default="auto")
    a = ap.parse_args(argv)
    nm.BACKEND = a.backend
    bags = [b for b in a.bags if (Path(b) / "metadata.yaml").exists()]
    if not bags:
        raise SystemExit("no bag folders given")
    groups = [[b] for b in bags] if not a.together else [bags]
    cents = []
    for g in groups:
        out = Path(a.out) if a.together or len(groups) == 1 else Path(f"{a.out}_{Path(g[0]).name}")
        c = estimate(g, a, out)
        if c is not None:
            cents.append((Path(g[0]).name if len(g) == 1 else "all", c))
    if len(cents) > 1:
        C = np.array([c for _, c in cents])
        print("centre of the estimated cable per bag (map): " +
              ", ".join(f"{n} ({x:.2f}, {y:.2f})" for n, (x, y) in cents))
        print(f"spread between bags: {np.linalg.norm(C - C.mean(0), axis=1).max():.2f} m "
              "(large = the cable moved or the localisation differed between runs)")


def estimate(bags, a, out):
    print(f"== {', '.join(Path(b).name for b in bags)}")
    hits, frames, mp = accumulate(bags, a.min_cost)
    if not hits:
        print("  no field cells with cost >= --min-cost: skipped")
        return None
    keys = np.array(list(hits.keys()))
    vals = np.array(list(hits.values()))
    if a.roi:
        xmin, xmax, ymin, ymax = a.roi
        cxy = (keys + 0.5) * RES
        m = (cxy[:, 0] >= xmin) & (cxy[:, 0] <= xmax) & (cxy[:, 1] >= ymin) & (cxy[:, 1] <= ymax)
        keys, vals = keys[m], vals[m]
    thr = max(a.min_hits, a.min_frac * vals.max())
    band = keys[vals >= thr]
    # erosion: keep the cells whose whole neighbourhood of radius `erode` is band -> centre line of the band
    bset = set(map(tuple, band.tolist()))
    rad = int(round(a.erode / RES))
    offs = [(i, j) for i in range(-rad, rad + 1) for j in range(-rad, rad + 1) if i * i + j * j <= rad * rad]
    core = [k for k in bset if all((k[0] + i, k[1] + j) in bset for i, j in offs)]
    if not core:
        print("  erosion removed everything (band thinner than expected): using the band cells")
        core = list(bset)
    pts = (np.array(core) + 0.5) * RES
    # thin to one point per 0.10 m cell
    sub = {}
    for p in pts:
        sub.setdefault((int(p[0] // 0.10), int(p[1] // 0.10)), p)
    pts = np.array(sorted(sub.values(), key=lambda p: (p[0], p[1])))
    span = np.linalg.norm(pts.max(0) - pts.min(0)) if len(pts) > 1 else 0.0
    print(f"{frames} grids, {len(keys)} map cells ever in the field, kept {len(band)} (hit >= {thr:.0f} frames), "
          f"centre line {len(pts)} points, extent {span:.2f} m, bbox x [{pts[:, 0].min():.2f}, "
          f"{pts[:, 0].max():.2f}] y [{pts[:, 1].min():.2f}, {pts[:, 1].max():.2f}]")

    out.parent.mkdir(parents=True, exist_ok=True)
    scen = {"scenario": a.scenario,
            "description": "cable position ESTIMATED from the semantic grids of the trials (cable_from_bags.py), "
                           "not measured",
            "goal_tolerance": 0.30,
            "objects": [{"name": "cable_estimated", "nav": "floor_hazard", "cloud": True, "estimated": True,
                         "thickness": 0.02, "points": [[round(float(x), 3), round(float(y), 3)] for x, y in pts]}]}
    with open(out.with_suffix(".yaml"), "w") as f:
        f.write("# ESTIMATED from the bags (cable as the robot saw it), see cable_from_bags.py. No goal: nav_metrics\n"
                "# uses the end of the global plan of each run.\n")
        yaml.safe_dump(scen, f, sort_keys=False, default_flow_style=None)
    print(f"-> {out.with_suffix('.yaml')}")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib not installed: no picture)")
        return pts.mean(0)
    fig, ax = plt.subplots(figsize=(7, 7))
    if mp is not None:
        g, r_m, ox, oy = mp
        img = np.where(g < 0, 0.85, np.where(g > 50, 0.0, 1.0))
        ax.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower",
                  extent=[ox, ox + g.shape[1] * r_m, oy, oy + g.shape[0] * r_m], zorder=0)
    allk = np.array(list(hits.keys()))
    allv = np.array(list(hits.values()))
    sc = ax.scatter((allk[:, 0] + 0.5) * RES, (allk[:, 1] + 0.5) * RES, c=allv, s=4, cmap="viridis", zorder=1)
    plt.colorbar(sc, ax=ax, label="frames with the cell in the field")
    ax.plot(pts[:, 0], pts[:, 1], ".", color="red", ms=4, zorder=2, label="estimated cable (centre line)")
    lo, hi = pts.min(0) - 2.0, pts.max(0) + 2.0
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_xlabel("x map [m]")
    ax.set_ylabel("y map [m]")
    ax.legend(loc="upper right")
    ax.set_title(", ".join(Path(b).name for b in bags) if len(bags) <= 2 else f"{len(bags)} trials")
    fig.tight_layout()
    fig.savefig(out.with_suffix(".png"), dpi=150)
    plt.close(fig)
    print(f"-> {out.with_suffix('.png')}")
    return pts.mean(0)


if __name__ == "__main__":
    main()
