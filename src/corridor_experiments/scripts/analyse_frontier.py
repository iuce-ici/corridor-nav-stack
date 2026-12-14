#!/usr/bin/env python3
"""3d-3 step 3: the planner's frontier goal (E5) and allowed speed (E6).

Every published path is checked against the cost grid and the track array of
its own scan, paired by exact stamp, and every allowed speed against the path
of its scan. The replay is written independently of the planner.

  E5  frontier plan at optimal cost:
      (a) the frontier is the furthest column a forward path (one column per
          step, at most one row sideways) reaches from the start cell through
          cells below 99, with each track passed on the side the path takes;
          the start cell is exempt;
      (b) the path starts at the start cell, moves forward one column per
          step, enters only cells below 99, and ends in that frontier column;
          it is empty only when nothing beyond the start column is reachable;
      (c) its cost equals the minimum cost to that column among paths that
          pass every track on the same side as this path. Which side is
          right is the side rule's business; E5 checks that, given the sides,
          nothing cheaper exists.
  E6  allowed speed: on every scan, /allowed_speed is the largest v with
          v^2 / (2 * 2.0) + 0.1 v <= L - 4.0 - 0.5,
      L the length of the published path, at most 2.0 m/s, 0 for an empty
      path; it is checked both as that closed form and as the inequality.

Step cost: length * (1 + c / 98), length 0.25 m straight or 0.25 * sqrt(2) m
diagonal, c the lateral cost of the cell entered against the reference line
(3d-3, R6c): by default the fitted centreline; for an obstacle whose near
face column has its centreline cell closed (99 or more) and whose near face
is within 15 m of the bumper (base_link x less 4.0), a straight ramp from
the vehicle, or from where the previous obstacle's reference left its gap,
to the middle of the open stretch on the path's side in the near face
column; beside it, while the centreline cell stays closed, the middle of the
open stretch on that side nearest the previous column's reference; then back
to the centreline at the slope of the approach. c = min(98, lround(98 (d/w)^2)),
d the distance to the reference, w the half width of the cell's open stretch
in its column, cell edges included. The reference is rebuilt here from the
recorded geometry, grid and tracks, with each track taken on the side the
path takes.

Usage (from ~/ros2_ws):
  python3 src/corridor_experiments/scripts/analyse_frontier.py bags/NAME [--sides]
  --sides  for each track, the side the path takes on each grid, and at every
           change of side why: how far each side reaches and whether it gets
           past the near face (a side that does not is closed), and the
           replayed costs C_R and C_L to the nearer of the two reaches, with
           nearer tracks held on the sides the path took
Record: /cost_grid /obstacle_tracks /planned_path /allowed_speed /corridor_geometry
"""
import heapq
import math
import sys

import numpy as np

TOPICS = ["/cost_grid", "/obstacle_tracks", "/planned_path", "/allowed_speed",
          "/corridor_geometry"]
BLOCKED = 99
BUMPER, DECEL, REACTION, MARGIN, V_MAX = 4.0, 2.0, 0.1, 0.5, 2.0
TRIGGER = 15.0           # near face to bumper, m: the reference ramps inside it
TOL = 1e-9


def allowed(length):
    room = length - BUMPER - MARGIN
    if room <= 0.0:
        return 0.0
    v = DECEL * (-REACTION + math.sqrt(REACTION * REACTION + 2.0 * room / DECEL))
    return min(V_MAX, max(0.0, v))


def frontier(cost, si, sj):
    ny, nx = cost.shape
    reach = np.zeros(ny, bool)
    reach[sj] = True
    far = si
    for i in range(si + 1, nx):
        prev = reach
        spread = prev.copy()
        spread[1:] |= prev[:-1]
        spread[:-1] |= prev[1:]
        reach = spread & (cost[:, i] < BLOCKED) & (cost[:, i] >= 0)
        if not reach.any():
            break
        far = i
    return far


def lround(v):
    return math.floor(v + 0.5) if v >= 0 else -math.floor(-v + 0.5)


def step_cost(c, diag, res):
    return (res * math.sqrt(2.0) if diag else res) * (1.0 + 1.0 * c / 98.0)


class Ref:
    """The planner's reference line, rebuilt independently (R6c)."""

    def __init__(self, cost, ox, oy, res, geo):
        self.cost, self.ox, self.oy, self.res = cost, ox, oy, res
        ny, nx = cost.shape
        self.ny, self.nx = ny, nx
        m = -math.tan(geo.heading_error)
        norm = math.sqrt(1.0 + m * m)
        c = -geo.lateral_offset * norm
        self.centre = [m * (ox + (i + 0.5) * res) + c for i in range(nx)]
        self.centre_row = [lround((self.centre[i] - oy) / res - 0.5) for i in range(nx)]
        self.half = np.full((ny, nx), 0.5 * res)
        for i in range(nx):
            j = 0
            while j < ny:
                if not self.passable(j, i):
                    j += 1
                    continue
                e = j
                while e + 1 < ny and self.passable(e + 1, i):
                    e += 1
                self.half[j:e + 1, i] = 0.5 * (e - j) * res + 0.5 * res
                j = e + 1

    def passable(self, j, i, shut=None):
        c = int(self.cost[j, i])
        return c < BLOCKED and c >= 0 and (shut is None or not shut[j, i])

    def lateral(self, j, i, y_ref):
        y = self.oy + (j + 0.5) * self.res
        r = abs(y - y_ref) / self.half[j, i]
        return min(98, lround(98.0 * r * r))

    def closed_centre(self, i):
        r = self.centre_row[i]
        return r < 0 or r >= self.ny or not self.passable(r, i)

    def stretch(self, i, y_obs, side, y_near, shut):
        best, found, out = math.inf, False, None
        j = 0
        while j < self.ny:
            if not self.passable(j, i, shut):
                j += 1
                continue
            e = j
            while e + 1 < self.ny and self.passable(e + 1, i, shut):
                e += 1
            lo, hi = self.oy + (j + 0.5) * self.res, self.oy + (e + 0.5) * self.res
            on_side = hi < y_obs if side == "R" else lo > y_obs
            if on_side:
                d = lo - y_near if y_near < lo else (y_near - hi if y_near > hi else 0.0)
                if d < best:
                    best, found, out = d, True, (j, e)
            j = e + 1
        return out if found else None

    def with_obstacle(self, ref, anchor, t, col, side, shut):
        y = list(ref)
        a0, y0 = anchor
        if not self.closed_centre(col) or t.x - BUMPER > TRIGGER or col <= a0:
            return y, anchor
        st = self.stretch(col, t.y, side, t.y, shut)
        if st is None:
            return y, anchor
        gap = self.oy + (0.5 * (st[0] + st[1]) + 0.5) * self.res
        for i in range(a0, col + 1):
            y[i] = y0 + (gap - y0) * (i - a0) / float(col - a0)
        slope = abs(gap - y0) / float(col - a0)
        e = col
        for i in range(col + 1, self.nx):
            if not self.closed_centre(i):
                break
            st = self.stretch(i, t.y, side, y[i - 1], shut)
            if st is None:
                break
            y[i] = self.oy + (0.5 * (st[0] + st[1]) + 0.5) * self.res
            e = i
        off = y[e] - self.centre[e]
        for i in range(e + 1, self.nx):
            mag = max(0.0, abs(off) - slope)
            off = -mag if off < 0.0 else mag
            y[i] = self.centre[i] + off
        return y, (e, y[e])


def reach_col(cost, si, sj, shut):
    """Furthest column reachable with the cells in `shut` closed as well."""
    ny, nx = cost.shape
    reach = np.zeros(ny, bool)
    reach[sj] = True
    far = si
    for i in range(si + 1, nx):
        spread = reach.copy()
        spread[1:] |= reach[:-1]
        spread[:-1] |= reach[1:]
        reach = spread & (cost[:, i] < BLOCKED) & (cost[:, i] >= 0) & ~shut[:, i]
        if not reach.any():
            break
        far = i
    return far


def best_cost(cost, si, sj, goal, shut, res, R, ref):
    """Dijkstra, forward moves only, to any cell of column `goal`, with the
    lateral cost against reference `ref`."""
    ny, nx = cost.shape
    dist = {(sj, si): 0.0}
    pq = [(0.0, sj, si)]
    while pq:
        d, j, i = heapq.heappop(pq)
        if d > dist.get((j, i), math.inf):
            continue
        if i == goal:
            return d
        for dj in (-1, 0, 1):
            nj, ni = j + dj, i + 1
            if nj < 0 or nj >= ny or ni > goal:
                continue
            c = int(cost[nj, ni])
            if c >= BLOCKED or c < 0 or shut[nj, ni]:
                continue
            nd = d + step_cost(R.lateral(nj, ni, ref[ni]), dj != 0, res)
            if nd < dist.get((nj, ni), math.inf):
                dist[(nj, ni)] = nd
                heapq.heappush(pq, (nd, nj, ni))
    return math.inf


def stamp(m):
    return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec


def load(uri):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = None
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
    sides = "--sides" in sys.argv
    if sides:
        sys.argv.remove("--sides")
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    data = load(sys.argv[1])
    n = unpaired = 0
    e5b = e5c = 0
    e6 = 0
    fronts, speeds, examples = [], [], []
    last_side = {}                 # track id -> (side, grid time)
    tally = {"R": 0, "L": 0}
    why_l = {"right closed": 0, "left cheaper by more than 3 %": 0, "kept left (within 10 %)": 0}
    changes = []
    ramps = []          # (scan time, near face, path y at the bumper column, reference y there)
    for st, path in sorted(data["/planned_path"].items()):
        grid = data["/cost_grid"].get(st)
        trk = data["/obstacle_tracks"].get(st)
        spd = data["/allowed_speed"].get(st)
        geo = data["/corridor_geometry"].get(st)
        if grid is None or trk is None or spd is None or geo is None:
            unpaired += 1
            continue
        n += 1
        res = grid.info.resolution
        nx, ny = grid.info.width, grid.info.height
        ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
        cost = np.array(grid.data, np.int64).reshape(ny, nx)
        si = int(round((0.0 - ox) / res - 0.5))
        sj = int(round((0.0 - oy) / res - 0.5))
        F0 = frontier(cost, si, sj)           # unconstrained
        cells = [(int(round((p.pose.position.y - oy) / res - 0.5)),
                  int(round((p.pose.position.x - ox) / res - 0.5))) for p in path.poses]
        yc_all = oy + (np.arange(ny) + 0.5) * res
        R = Ref(cost, ox, oy, res, geo)
        ref, anchor = list(R.centre), (si, 0.0)

        # (b) shape of the path
        bad_b = False
        if not cells:
            bad_b = F0 != si
        else:
            if cells[0] != (sj, si):
                bad_b = True
            for (j0, i0), (j1, i1) in zip(cells, cells[1:]):
                if i1 != i0 + 1 or abs(j1 - j0) > 1:
                    bad_b = True
                c = int(cost[j1, i1])
                if c >= BLOCKED or c < 0:
                    bad_b = True

        # The sides the path takes, nearest track first, and the frontier
        # under those sides: the path must end there.
        length = 0.0
        ycol = {i: oy + (j + 0.5) * res for j, i in cells}
        shut = np.zeros_like(cost, bool)
        held = np.zeros_like(cost, bool)
        for t in sorted(trk.tracks, key=lambda t: t.x):
            col = int(round((t.x - ox) / res - 0.5))
            if col <= si or col >= F0 or col not in ycol:
                continue
            yp = ycol[col]
            side = "R" if yp < t.y else ("L" if yp > t.y else "?")
            sr = held.copy(); sr[yc_all >= t.y, col] = True
            sl = held.copy(); sl[yc_all <= t.y, col] = True
            ref_r = R.with_obstacle(ref, anchor, t, col, "R", sr)
            ref_l = R.with_obstacle(ref, anchor, t, col, "L", sl)
            if sides and side in ("R", "L"):
                rr, rl = reach_col(cost, si, sj, sr), reach_col(cost, si, sj, sl)
                open_r, open_l = rr > col, rl > col
                cr = cl = math.nan
                if open_r and open_l:
                    common = min(rr, rl)
                    cr = best_cost(cost, si, sj, common, sr, res, R, ref_r[0])
                    cl = best_cost(cost, si, sj, common, sl, res, R, ref_l[0])
                m = (cl - cr) / min(cl, cr) if open_r and open_l else math.nan
                tally[side] += 1
                prev = last_side.get(t.id, (None, None))[0]
                if side == "L":
                    if not open_r:
                        why_l["right closed"] += 1
                    elif prev == "L":
                        why_l["kept left (within 10 %)"] += 1
                    else:
                        why_l["left cheaper by more than 3 %"] += 1
                if prev is not None and prev != side:
                    changes.append(
                        f"  {st / 1e9:8.3f} s  track {t.id} near face {t.x:5.2f} m, y {t.y:+.2f}: "
                        f"{prev} -> {side}; right reaches {(rr - si) * res:.2f} m, left "
                        f"{(rl - si) * res:.2f} m (past the face at {(col - si) * res:.2f} m: "
                        f"R {'yes' if open_r else 'NO'}, L {'yes' if open_l else 'NO'}); "
                        f"C_R {cr:.3f}, C_L {cl:.3f}, m {m:+.3f}")
                last_side[t.id] = (side, st)
            if side == "R":
                shut[yc_all >= t.y, col] = True
                held[yc_all >= t.y, col] = True
                ref, anchor = ref_r
            elif side == "L":
                shut[yc_all <= t.y, col] = True
                held[yc_all <= t.y, col] = True
                ref, anchor = ref_l
        bump = int(round((BUMPER - ox) / res - 0.5))
        if any(abs(ref[i] - R.centre[i]) > 1e-9 for i in range(si, min(len(ref), si + 4))) and bump in ycol:
            ramps.append((st, ycol[bump], ref[bump]))
        F = reach_col(cost, si, sj, shut) if cells else F0
        fronts.append((F - si) * res)
        if cells and cells[-1][1] != F:
            bad_b = True
        e5b += bad_b

        # (c) optimal to that frontier under the path's own sides
        if cells and not bad_b:
            pcost = 0.0
            for (j0, i0), (j1, i1) in zip(cells, cells[1:]):
                pcost += step_cost(R.lateral(j1, i1, ref[i1]), j1 != j0, res)
                length += res * math.sqrt(2.0) if j1 != j0 else res
            opt = best_cost(cost, si, sj, F, shut, res, R, ref)
            if abs(opt - pcost) > 1e-6 * max(1.0, opt):
                e5c += 1
                if len(examples) < 10:
                    examples.append(f"  path {st / 1e9:.3f} s: cost {pcost:.6f}, optimum {opt:.6f}, frontier {F}")

        # E6
        v = spd.twist.linear.x
        want = allowed(length) if cells else 0.0
        room = length - BUMPER - MARGIN
        law_ok = (v == 0.0) or (v * v / (2 * DECEL) + REACTION * v <= room + TOL)
        if abs(v - want) > TOL or not law_ok or v > V_MAX + TOL or v < 0:
            e6 += 1
            if len(examples) < 10:
                examples.append(f"  speed {st / 1e9:.3f} s: published {v:.6f}, replay {want:.6f}, path {length:.3f} m")
        speeds.append(v)

    print(f"bag: {sys.argv[1]}, paths checked {n}; without grid, tracks or speed of the same "
          f"stamp {unpaired}")
    fr = np.array(fronts) if fronts else np.zeros(1)
    sp = np.array(speeds) if speeds else np.zeros(1)
    print(f"frontier ahead of base_link: min {fr.min():.2f} m, median {np.median(fr):.2f} m, "
          f"max {fr.max():.2f} m; allowed speed min {sp.min():.2f}, median {np.median(sp):.2f} m/s; "
          f"scans at speed 0: {int((sp == 0).sum())}")
    print(f"E5  path shape and frontier (b): {e5b} failing paths; optimal under its sides (c): "
          f"{e5c} failing -> {'PASS' if e5b == 0 and e5c == 0 and n > 0 else 'FAIL'}")
    print(f"E6  allowed speed: {e6} failing scans -> {'PASS' if e6 == 0 and n > 0 else 'FAIL'}")
    for e in examples:
        print(e)
    if ramps:
        py = np.array([r[1] for r in ramps])
        print(f"reference ramping (R6c) on {len(ramps)} paths: path y at the bumper column "
              f"median {np.median(py):+.2f} m, range {py.min():+.2f} to {py.max():+.2f} m; first at "
              f"{ramps[0][0] / 1e9:.3f} s")
    else:
        print("reference ramping (R6c) on 0 paths")
    if sides:
        print(f"sides taken by the paths: R {tally['R']}, L {tally['L']}; left taken because: "
              + ", ".join(f"{k} {v}" for k, v in why_l.items()))
        print(f"changes of side: {len(changes)}")
        for c in changes:
            print(c)


if __name__ == "__main__":
    main()
