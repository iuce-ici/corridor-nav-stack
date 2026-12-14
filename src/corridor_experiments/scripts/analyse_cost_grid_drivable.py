#!/usr/bin/env python3
"""3d-3 step 2: the cost grid built on /drivable.

Every cost grid is replayed from the recorded inputs of its own scan, paired
by exact stamp: /corridor_geometry, /obstacle_tracks and /drivable. The replay
is written independently of the node from the agreed rules, so a grid that
differs is a fault in one of the two. Ground truth is read only for G2, as
test apparatus; the system under test never reads it.

  G1  replay: every published cost grid equals the replay, cell for cell; no
      grid published for a scan whose geometry was invalid
  G2  against ground truth: every cell whose centre lies within the tight
      radius of a true box is 100, and every cell beyond 3.0 m from the true
      centreline (the wall at 4.0 m less the tight radius) is 100

Rules, as agreed: walls from the fitted geometry as in 3d-1 (lethal beyond
half width less 1.0 m, blocked beyond half width less 1.3 m, quadratic lateral
cost 0 to 98 inside); each track a padded region from its near face to its
near face plus its reported length, y across its measured width (no lateral
pad since the drivable map carries the obstacle's extent),
lethal within 1.0 m and blocked within 1.3 m; every non-drivable cell (value
other than 0, or outside the drivable grid) inflated the same way, distance
measured from the cell centre to that cell's square; outside the drivable
grid ahead and to the sides counts as non-drivable, behind the rear axle
(x < 0) does not, the vehicle's own body being there. No shadow.

Usage (from ~/ros2_ws):
  python3 src/corridor_experiments/scripts/analyse_cost_grid_drivable.py bags/NAME \\
      src/corridor_sim/worlds/corridor_SCENARIO.obstacles.json [--diff]
Record: /cost_grid /drivable /corridor_geometry /obstacle_tracks /model/vehicle/pose
"""
import json
import math
import sys

import numpy as np

RES, X_MAX, Y_HALF = 0.25, 30.0, 6.0
TIGHT, LOOSE, PAD, COST_MAX = 1.0, 1.3, 0.0, 98
HALF_CORRIDOR = 4.0
TOPICS = ["/cost_grid", "/drivable", "/corridor_geometry", "/obstacle_tracks",
          "/model/vehicle/pose"]

NX = int(round(X_MAX / RES)) + 1
NY = 2 * int(round(Y_HALF / RES)) + 1
XS = np.arange(NX) * RES
YS = -Y_HALF + np.arange(NY) * RES
XB, YB = np.meshgrid(XS, YS)                       # rows y, columns x, as the grid


def kernel():
    """Offsets (di, dj) whose cell centre lies within LOOSE of the square of
    the cell at that offset, with the value they get."""
    h = 0.5 * RES
    reach = int(math.ceil((LOOSE + h) / RES))
    out = []
    for di in range(-reach, reach + 1):
        for dj in range(-reach, reach + 1):
            dx = max(0.0, abs(di) * RES - h)
            dy = max(0.0, abs(dj) * RES - h)
            d = math.hypot(dx, dy)
            if d <= TIGHT:
                out.append((di, dj, 100))
            elif d <= LOOSE:
                out.append((di, dj, 99))
    return reach, out


REACH, KERNEL = kernel()


def replay(lateral_offset, heading_error, corridor_width, drv, tracks):
    """drv: (NY, NX) int array from /drivable. tracks: list of (x, y, length,
    width). Returns the (NY, NX) cost grid the rules give."""
    m = -math.tan(heading_error)
    norm = math.sqrt(1.0 + m * m)
    c = -lateral_offset * norm
    half_w = 0.5 * corridor_width
    wall_lethal = half_w - TIGHT
    wall_block = half_w - LOOSE

    d = (YB - (m * XB + c)) / norm
    ad = np.abs(d)
    r = ad / wall_block
    lat = np.floor(float(COST_MAX) * r * r + 0.5)    # lround, all values >= 0
    val = np.where(ad > wall_lethal, 100, np.where(ad > wall_block, 99, lat)).astype(np.int64)

    # Non-drivable cells, with a band outside the grid counted non-drivable
    # ahead and to the sides, but not behind the rear axle.
    src = np.ones((NY + 2 * REACH, NX + 2 * REACH), bool)
    src[:, :REACH] = False
    src[REACH:REACH + NY, REACH:REACH + NX] = drv != 0
    infl = np.zeros((NY, NX), np.int64)
    for di, dj, v in KERNEL:
        # A source at grid (j, i) raises (j + dj, i + di); seen from the
        # target, the source sits at (jj - dj, ii - di).
        sh = src[REACH - dj:REACH - dj + NY, REACH - di:REACH - di + NX]
        infl = np.where(sh, np.maximum(infl, v), infl)
    val = np.maximum(val, infl)

    for (tx, ty, tl, tw) in tracks:
        half = 0.5 * tw + PAD
        x0, x1, ylo, yhi = tx, tx + max(0.0, tl), ty - half, ty + half
        dx = np.maximum(np.maximum(0.0, x0 - XB), XB - x1)
        dy = np.maximum(np.maximum(0.0, ylo - YB), YB - yhi)
        dist = np.hypot(dx, dy)
        live = val != 100
        val = np.where(live & (dist <= TIGHT), 100,
                       np.where(live & (dist <= LOOSE), np.maximum(val, 99), val))
    return val


def stamp(m):
    return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load(uri):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    for sid in ("", "mcap", "sqlite3"):
        try:
            r = rosbag2_py.SequentialReader()
            r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=sid),
                   rosbag2_py.ConverterOptions("", ""))
            break
        except Exception:
            r = None
    if r is None:
        sys.exit(f"could not open {uri}")
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    miss = [t for t in TOPICS if t not in types]
    if miss:
        sys.exit(f"missing topics {miss}")
    cls = {t: get_message(types[t]) for t in TOPICS}
    r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
    out = {t: {} for t in TOPICS}
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        out[topic].setdefault(stamp(m), m)
    return out


def main():
    show = "--diff" in sys.argv
    if show:
        sys.argv.remove("--diff")
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    data = load(sys.argv[1])
    spec = json.load(open(sys.argv[2]))
    sx, sy, _ = spec["size"]
    boxes = [(o["x"], o["y"]) for o in spec["obstacles"]]
    truth = sorted((s, m.pose) for s, m in data["/model/vehicle/pose"].items())
    tt = np.array([s for s, _ in truth], float)

    n = mism = grids_diff = no_inputs = invalid_published = 0
    g2_box = g2_wall = 0
    lane = []
    shown = 0
    for st, cg in sorted(data["/cost_grid"].items()):
        geo = data["/corridor_geometry"].get(st)
        drv = data["/drivable"].get(st)
        trk = data["/obstacle_tracks"].get(st)
        if geo is None or drv is None or trk is None:
            no_inputs += 1
            continue
        if not geo.valid:
            invalid_published += 1
            continue
        if (cg.info.width, cg.info.height) != (NX, NY) or (drv.info.width, drv.info.height) != (NX, NY):
            sys.exit("grid layout is not the agreed 121 by 49")
        n += 1
        cost = np.array(cg.data, np.int64).reshape(NY, NX)
        dg = np.array(drv.data, np.int64).reshape(NY, NX)
        tracks = [(t.x, t.y, t.length, t.width) for t in trk.tracks]
        rep = replay(geo.lateral_offset, geo.heading_error, geo.corridor_width, dg, tracks)
        diff = cost != rep
        if diff.any():
            grids_diff += 1
            mism += int(diff.sum())
            if show and shown < 30:
                for j, i in zip(*np.nonzero(diff)):
                    if shown < 30:
                        shown += 1
                        print(f"  grid {st / 1e9:8.3f} s  cell x {XS[i]:5.2f} y {YS[j]:+5.2f}: "
                              f"node {cost[j, i]:3d}, replay {rep[j, i]:3d}, drivable {dg[j, i]:3d}")

        # Widest |y| a new path may use, in the columns ahead of the bumper.
        open_ = cost[:, XS > 4.0] < 99
        if open_.any():
            lane.append(float(np.max(np.abs(YB[:, XS > 4.0][open_]))))

        # G2, ground truth.
        i = int(np.clip(np.searchsorted(tt, st), 1, len(tt) - 1))
        if abs(tt[i - 1] - st) < abs(tt[i] - st):
            i -= 1
        T = truth[i][1]
        vx, vy, vth = T.position.x, T.position.y, yaw(T.orientation)
        ct, stt = math.cos(vth), math.sin(vth)
        WX = vx + ct * XB - stt * YB
        WY = vy + stt * XB + ct * YB
        for bx, by in boxes:
            dx = np.maximum(0.0, np.abs(WX - bx) - sx / 2)
            dy = np.maximum(0.0, np.abs(WY - by) - sy / 2)
            g2_box += int(((np.hypot(dx, dy) <= TIGHT) & (cost != 100)).sum())
        g2_wall += int(((np.abs(WY) > HALF_CORRIDOR - TIGHT + 0.02) & (cost != 100)).sum())

    print(f"bag: {sys.argv[1]}, cost grids replayed {n}; without all three inputs recorded "
          f"{no_inputs}; published on invalid geometry {invalid_published}")
    ok1 = mism == 0 and invalid_published == 0 and n > 0
    print(f"G1  node against replay: {mism} differing cells in {grids_diff} of {n} grids -> "
          f"{'PASS' if ok1 else 'FAIL'}")
    print(f"G2  truth: {g2_box} cells within 1.0 m of a true box not 100, {g2_wall} cells "
          f"beyond 3.0 m from the true centreline not 100 -> "
          f"{'PASS' if g2_box == 0 and g2_wall == 0 else 'FAIL'}")
    if lane:
        lv = np.array(lane)
        print(f"widest |y| open to a new path ahead of the bumper: median {np.median(lv):.2f} m, "
              f"range {lv.min():.2f} to {lv.max():.2f} m")


if __name__ == "__main__":
    main()
