#!/usr/bin/env python3
"""Generate final/map/lanelet2_map.osm for the final project (Option 2, corridor).

The route follows the handout (Final challenge, slides 4-8), mirrored onto our
map of rosbag2_2026_12_11-16_58_43 (map frame = GLIM frame, metres):

  1 parking   start (15, 0) heading -x; slight right turn into the first parking
              recess behind the corridor wall line (x 5.2..12, y ~2.1), stop line
              inside it, slight left turn back out
  2 U-turn    left turn into the elevator spur (x -5.7..-4.0), U-turn inside the
              4 x 4 m room in front of the elevators (around (-5.6, -10)), back up
              the spur; start and end of the segment at the same place
  3 obstacle  north along x ~ -5..-6, y 0..23.6 (widest at y 11.5-13.5, x ~-5.1)
  4 speed     right turn into the top corridor (y ~25.6), speed bump at x ~4.2
              (IMU: two hits at x 4.0 and 4.5), 1 m/s until past it, then 3.33 m/s (12 km/h)

  5 return    (no challenge) right turn at x 18 into the right corridor, back to
              the start: the map is one loop

Usage:  python3 final/make_lanelet2.py [--plot PNG]     (from the repo root)
The geometry numbers below were measured on final/map/pointcloud_map.pcd; see
final/README or the commit message for how.
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
MAP_DIR = ROOT / 'final' / 'map'
TRAJ = ROOT / 'final' / 'glim' / 'traj_lidar.txt'
LIDAR_HEIGHT = 0.276          # LiDAR above the floor, from the drive
MIN_RADIUS = 1.4              # car C turns at ~1.3 m; never ask for less

# ---------------------------------------------------------------- geometry
def line(a, b, step=0.25):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(2, int(math.ceil(np.linalg.norm(b - a) / step)) + 1)
    return np.linspace(a, b, n)


def shift(a, b, axis, step=0.25):
    """Cosine lane shift from a to b, advancing along `axis` (0 = x, 1 = y)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(3, int(math.ceil(abs(b[axis] - a[axis]) / step)) + 1)
    s = np.linspace(0, 1, n)
    w = (1 - np.cos(np.pi * s)) / 2
    p = np.outer(1 - w, a) + np.outer(w, b)
    p[:, axis] = a[axis] + (b[axis] - a[axis]) * s
    return p


class Turtle:
    """Arcs and straights from a pose; heading in radians, left turn positive."""
    def __init__(self, x, y, th):
        self.p = [(x, y)]
        self.x, self.y, self.th = x, y, th

    def straight(self, d, step=0.25):
        n = max(1, int(math.ceil(d / step)))
        for i in range(1, n + 1):
            self.p.append((self.x + d * i / n * math.cos(self.th),
                           self.y + d * i / n * math.sin(self.th)))
        self.x, self.y = self.p[-1]
        return self

    def arc(self, r, ang, step=0.2):
        """ang > 0 turns left, < 0 right."""
        sgn = 1 if ang > 0 else -1
        cx = self.x - sgn * r * math.sin(self.th)
        cy = self.y + sgn * r * math.cos(self.th)
        a0 = math.atan2(self.y - cy, self.x - cx)
        n = max(2, int(math.ceil(abs(ang) * r / step)))
        for i in range(1, n + 1):
            a = a0 + ang * i / n
            self.p.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        self.x, self.y = self.p[-1]
        self.th += ang
        return self

    def pts(self):
        return np.array(self.p)


def curvature(P):
    d1 = np.gradient(P, axis=0)
    d2 = np.gradient(d1, axis=0)
    num = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
    den = np.linalg.norm(d1, axis=1) ** 3 + 1e-12
    return np.abs(num / den)


def normals(P):
    d = np.gradient(P, axis=0)
    d /= np.linalg.norm(d, axis=1)[:, None] + 1e-12
    return np.c_[-d[:, 1], d[:, 0]]          # left-hand normal


# ---------------------------------------------------------------- the route
X0 = -4.85            # spur centreline, shared by the way in and the way out
Y_SPUR = -2.1         # spur entrance: start and end of segment 2
YL = -0.3             # segment 1 driving line (south half of the corridor)
STOP_X = 8.3          # parking stop line, inside the first recess (x 5.2..12)


def bay_y(x):
    """Middle of the parking recess: the corridor wall line (the red line on the
    team's map, y 1.4 at x 4.2, slope 0.06) plus 0.44 m. The recess is 0.85 m deep."""
    return 1.4 + (x - 4.2) * 0.06 + 0.44
YT = 25.6             # top corridor centreline
X_BUMP = 4.2
# where the slow lanelet ends: the rear axle (base_link) has cleared the bump. The car's IMU
# pitch spikes as each axle crosses it, front at base_link x 4.21-4.35 and rear at 4.51-4.72
# (bags rosbag2_2026_12_18-15_34_22 and -16_15_57), so in the localized frame the bump sits
# nearer x 4.6 than 4.2. Was X_BUMP + 1.3 = 5.5, which held 1 m/s about 2.5 s past the bump;
# 4.75: the old 4a has nodes at x 4.754, where the map edit put the boundary, moving no point
X_BUMP_CLEAR = 4.75
X_END = 17.8          # goal of segment 4: the straight ends at x ~18, the return corner starts there


def bulb():
    """U-turn in the room: in at X0 heading -y, out at X0 heading +y.

    Left arc (toward the open east side), a long right arc round the room,
    then a left arc back onto X0. Parameters picked by clearance search."""
    a, R, r, ys = BULB
    t = Turtle(X0, ys, -math.pi / 2)
    t.arc(r, math.radians(a)).arc(R, -math.radians(180 + a + BULB_B))
    t.arc(r, math.radians(BULB_B))
    return t


def bulb_b(a, R, r, ys):
    """Solve the exit arc angle b so the bulb ends on x = X0."""
    def xend(b):
        t = Turtle(X0, ys, -math.pi / 2)
        t.arc(r, math.radians(a)).arc(R, -math.radians(180 + a + b)).arc(r, math.radians(b))
        return t.x - X0
    lo, hi = 0.0, 170.0
    if xend(lo) * xend(hi) > 0:
        return None
    for _ in range(50):
        mid = (lo + hi) / 2
        if xend(lo) * xend(mid) <= 0:
            hi = mid
        else:
            lo = mid
    return (lo + hi) / 2


def left_corridor():
    """Segment 3 centreline: clamped spline through the measured free-space middles.

    y 11.5-13 runs away from the west wall into the wide part of the corridor
    (free x -6.6..-2.6), where the lane is widest: the place for the obstacle.
    Returns the polyline and the cut indices (one lanelet)."""
    from scipy.interpolate import CubicSpline
    ky = np.array([Y_SPUR, 1.5, 4.0, 7.0, 9.5, 11.5, 13.0, 17.75, 20.5, 23.6])
    kx = np.array([X0, -5.02, -4.95, -5.12, -5.6, -5.1, -5.1, -6.15, -6.05, -5.95])
    cs = CubicSpline(ky, kx, bc_type=((1, 0.0), (1, 0.0)))
    y = np.linspace(Y_SPUR, 23.6, int((23.6 - Y_SPUR) / 0.25) + 1)
    P = np.c_[cs(y), y]
    return P, [0, len(P) - 1]


XR_BOTTOM = 19.85     # right corridor middle where it meets the bottom corridor


def right_corridor(top):
    """Return lane centreline, heading -y: spline through the measured middles."""
    from scipy.interpolate import CubicSpline
    ky = np.array([YL + 1.8, 3.0, 5.0, 8.0, 11.0, 14.0, 17.0, 19.5, 22.0, top[1]])
    kx = np.array([XR_BOTTOM, 19.85, 19.8, 19.75, 19.5, 19.6, 19.4, 19.05, 19.25, top[0]])
    cs = CubicSpline(ky, kx, bc_type=((1, 0.0), (1, 0.0)))
    y = np.linspace(top[1], YL + 1.8, int((top[1] - YL - 1.8) / 0.25) + 1)
    P = np.c_[cs(y), y]
    P[0] = top
    return P


BULB = None
BULB_B = None


def route(S):
    """Ordered lanelets: (name, centreline, speed km/h, extra)."""
    L = []
    # the curve starts 0.8 m ahead of the start pose: from 0.2 m the car once never left it
    L.append(('1a approach', line((16.5, YL), (14.2, YL)), 3.6, {}))
    L.append(('1b into parking', shift((14.2, YL), (9.6, bay_y(9.6)), 0), 2.5, {}))
    L.append(('1c parking', line((9.6, bay_y(9.6)), (8.0, bay_y(8.0))), 2.5, {'stop_x': STOP_X}))
    L.append(('1d out of parking', shift((8.0, bay_y(8.0)), (3.0, YL), 0), 2.5, {}))
    rc = 1.8
    L.append(('1e to corner', line((3.0, YL), (X0 + rc, YL)), 3.6, {}))
    c1 = Turtle(X0 + rc, YL, math.pi).arc(rc, math.pi / 2).pts()
    c1[-1] = (X0, YL - rc)
    L.append(('1f corner left', c1, 3.6, {'turn': 'left'}))
    ys = BULB[3]
    L.append(('2a spur in', line((X0, YL - rc), (X0, ys)), 3.6, {}))
    b = bulb().pts()
    b[-1, 0] = X0
    L.append(('2b U-turn', b, 3.6, {'turn': 'right'}))
    L.append(('2c spur out', line(b[-1], (X0, YL - rc)), 3.6, {}))
    lc, idx = left_corridor()
    lc[0] = (X0, YL - rc)
    L.append(('3 obstacle corridor', lc, 3.6, {'wide': True, 'split_at': idx}))
    rc2 = YT - 23.6
    c2 = Turtle(lc[-1, 0], 23.6, math.pi / 2).arc(rc2, -math.pi / 2).pts()
    L.append(('3d corner right', c2, 3.6, {'turn': 'right'}))
    x4 = c2[-1, 0]
    L.append(('4a bump', line((x4, YT), (X_BUMP_CLEAR, YT)), 3.6, {}))
    # fast to the end of the straight: the goal stop itself slows the car down
    # ("slow down towards the end"); a 3.6 km/h lanelet before it cut the time at speed
    L.append(('4b fast', line((X_BUMP_CLEAR, YT), (18.0, YT)), 12.0, {}))
    # 5: the way back to the start, no challenge (handout: the side with no lane).
    # Right turn into the right corridor, down its measured middle, right turn
    # into the bottom corridor, ending on 1a's first nodes: the map is a loop
    c5 = Turtle(18.0, YT, 0.0).arc(1.4, -math.pi / 2).pts()
    L.append(('5a corner right', c5, 3.6, {'turn': 'right'}))
    L.append(('5b right corridor', right_corridor(c5[-1]), 3.6, {}))
    r5 = 1.8
    c6 = Turtle(XR_BOTTOM, YL + r5, -math.pi / 2).arc(r5, -math.pi / 2).pts()
    L.append(('5c corner right', c6, 3.6, {'turn': 'right'}))
    L.append(('5d to start', line(c6[-1], (16.5, YL)), 3.6, {}))
    return L


CHORD_TOL = 0.04       # m: Autoware's chord centreline may leave ours by this much


def split_points(P):
    """Indices cutting P into pieces each within CHORD_TOL of its own chord."""
    cuts, i0 = [0], 0
    while i0 < len(P) - 1:
        j = i0 + 1
        while j + 1 < len(P):
            a, b = P[i0], P[j + 1]
            d = b - a
            L = np.linalg.norm(d)
            seg = P[i0:j + 2]
            dev = np.abs(np.cross(d, seg - a)) / max(L, 1e-9)
            if dev.max() > CHORD_TOL or L > 4.5:
                break
            j += 1
        cuts.append(j)
        i0 = j
    return cuts


# ---------------------------------------------------------------- map data
def load_map():
    raw = (MAP_DIR / 'pointcloud_map.pcd').read_bytes()
    h = raw.index(b'DATA binary\n') + 12
    M = np.frombuffer(raw[h:], dtype='<f4').reshape(-1, 4).astype(float)
    T = np.loadtxt(TRAJ)
    from scipy.spatial import cKDTree
    tt = cKDTree(T[:, 1:3])
    _, ip = tt.query(M[:, :2])
    hz = M[:, 2] - (T[ip, 3] - LIDAR_HEIGHT)
    S = M[(hz > 0.25) & (hz < 1.8), :2]          # walls, pillars, furniture
    return S, cKDTree(S), T, tt


def floor_z(T, tt, xy):
    _, i = tt.query(xy)
    return T[i, 3] - LIDAR_HEIGHT


def pick_bulb(Stree):
    """Search the U-turn shape that keeps the most room to the walls."""
    best = None
    for ys in np.arange(-8.6, -7.4, 0.2):
        for a in range(0, 61, 5):
            for R in np.arange(MIN_RADIUS, 1.81, 0.05):
                for r in np.arange(MIN_RADIUS, 2.61, 0.2):
                    b = bulb_b(a, R, r, ys)
                    if b is None:
                        continue
                    t = Turtle(X0, ys, -math.pi / 2)
                    t.arc(r, math.radians(a)).arc(R, -math.radians(180 + a + b)).arc(r, math.radians(b))
                    P = t.pts()
                    if t.y > -6.0:                   # must be back on x0 low in the spur
                        continue
                    d, _ = Stree.query(P)
                    score = d.min()
                    if best is None or score > best[0] + 1e-3 or (
                            abs(score - best[0]) < 1e-3 and len(P) < best[2]):
                        best = (score, (a, R, r, ys, b), len(P))
    return best


def bounds(P, Stree, wide, hw=0.5):
    nrm = normals(P)
    if not wide:
        return P + hw * nrm, P - hw * nrm
    # widen where the corridor allows (room to avoid an obstacle), keep 0.2 m off walls
    out = []
    for side in (1, -1):
        w = np.empty(len(P))
        for i, (p, n) in enumerate(zip(P, nrm)):
            free = 1.2
            for s in np.arange(0.3, 1.45, 0.05):
                q = p + side * s * n
                if Stree.query(q)[0] < 0.2:
                    free = s - 0.05
                    break
            w[i] = np.clip(free - 0.2, hw, 1.2)
        k = 4                                           # running min, then smooth
        w = np.array([w[max(0, i - k):i + k + 1].min() for i in range(len(w))])
        w = np.convolve(np.pad(w, 3, mode='edge'), np.ones(7) / 7, mode='valid')
        w[0] = w[-1] = hw
        out.append(w)
    # symmetric: Autoware takes the lane middle between the bounds as the centre the
    # avoidance module shifts from; widening one side only moved that middle off our
    # centreline and the avoidance path came out 0.17 m off a box on the centreline
    w = np.minimum(out[0], out[1])
    return P + w[:, None] * nrm, P - w[:, None] * nrm


# ---------------------------------------------------------------- OSM writer
class Osm:
    def __init__(self, T, tt):
        self.T, self.tt = T, tt
        self.nid = 0
        self.nodes, self.ways, self.rels = [], [], []

    def _id(self):
        self.nid += 1
        return self.nid

    def node(self, xy):
        i = self._id()
        self.nodes.append((i, xy[0], xy[1], floor_z(self.T, self.tt, xy)))
        return i

    def way(self, ids, tags):
        i = self._id()
        self.ways.append((i, ids, tags))
        return i

    def rel(self, members, tags):
        i = self._id()
        self.rels.append((i, members, tags))
        return i

    def write(self, path):
        o = ['<?xml version="1.0" encoding="UTF-8"?>', '<osm generator="final/make_lanelet2.py">',
             '  <MetaInfo format_version="1" map_version="5" validation_version="1"/>']
        for i, x, y, z in self.nodes:
            o += [f'  <node id="{i}" lat="" lon="">', f'    <tag k="local_x" v="{x:.4f}"/>',
                  f'    <tag k="local_y" v="{y:.4f}"/>', f'    <tag k="ele" v="{z:.4f}"/>', '  </node>']
        for i, ids, tags in self.ways:
            o.append(f'  <way id="{i}">')
            o += [f'    <nd ref="{n}"/>' for n in ids]
            o += [f'    <tag k="{k}" v="{v}"/>' for k, v in tags.items()]
            o.append('  </way>')
        for i, mem, tags in self.rels:
            o.append(f'  <relation id="{i}">')
            o += [f'    <member type="{t}" role="{r}" ref="{ref}"/>' for t, r, ref in mem]
            o += [f'    <tag k="{k}" v="{v}"/>' for k, v in tags.items()]
            o.append('  </relation>')
        o.append('</osm>')
        Path(path).write_text('\n'.join(o) + '\n')


def main():
    global BULB, BULB_B
    ap = argparse.ArgumentParser()
    ap.add_argument('--plot', help='write an overview PNG here')
    ap.add_argument('--out', default=str(MAP_DIR / 'lanelet2_map.osm'))
    args = ap.parse_args()

    S, Stree, T, tt = load_map()
    # U-turn fixed by hand: turn in deeper in the room and be straight again before the
    # entrance; the car hit the doorway with the searched shape, still turning there
    a, R, r, ys = 35, 1.2, 1.0, -9.0
    b = bulb_b(a, R, r, ys)
    score = Stree.query(Turtle(X0, ys, -math.pi / 2).arc(r, math.radians(a))
                        .arc(R, -math.radians(180 + a + b)).arc(r, math.radians(b)).pts())[0].min()
    BULB, BULB_B = (a, R, r, ys), b
    print(f'U-turn: left {a} deg r {r:.2f}, right {180 + a + b:.0f} deg R {R:.2f}, '
          f'left {b:.0f} deg r {r:.2f}, enters at y {ys:.1f}; closest wall {score:.2f} m')

    L = route(S)
    osm = Osm(T, tt)
    prev = None          # (left_end_id, right_end_id, end_xy) of the previous lanelet
    report = []
    for name, P, v, ex in L:
        P = np.asarray(P, float)
        # drop duplicate consecutive points
        keep = np.r_[True, np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-3]
        P = P[keep]
        lb, rb = bounds(P, Stree, ex.get('wide', False))
        ex['_bounds'] = (lb, rb)
        # consecutive lanelets share their joint nodes, which is what makes them
        # 'following' in lanelet2; same-place-but-unrelated (corner end vs. the
        # way out of the spur) gets new nodes because only the previous one is reused
        reuse = prev is not None and np.linalg.norm(prev[2] - P[0]) < 1e-3
        lid = [prev[0] if reuse else osm.node(lb[0])] + [osm.node(q) for q in lb[1:]]
        rid = [prev[1] if reuse else osm.node(rb[0])] + [osm.node(q) for q in rb[1:]]
        tags = {'type': 'lanelet', 'subtype': 'road', 'speed_limit': f'{v:g}',
                'location': 'urban', 'one_way': 'yes'}
        if 'turn' in ex:
            tags['turn_direction'] = ex['turn']
        # Autoware rebuilds each lanelet's centreline from its bounds every
        # center_line_resolution (5 m): on a curve that is a chord (the U-turn became a
        # triangle and the validator stopped the car). Our own centreline (a
        # 'centerline' member, read as waypoints) fixes that, but the path then follows
        # it even when the avoidance module shifts: the car stopped at the box. So every
        # lanelet carries it except the obstacle corridor, which is gentle enough for
        # 5 m chords. (Cutting curves into short lanelets instead broke the U-turn spur.)
        cuts = ex.get('split_at', [0, len(P) - 1])
        for c0, c1 in zip(cuts[:-1], cuts[1:]):
            wl = osm.way(lid[c0:c1 + 1], {'type': 'line_thin', 'subtype': 'solid'})
            wr = osm.way(rid[c0:c1 + 1], {'type': 'line_thin', 'subtype': 'solid'})
            mem = [('way', 'left', wl), ('way', 'right', wr)]
            if not ex.get('wide'):
                wc = osm.way([osm.node(q) for q in P], {'type': 'line_thin', 'subtype': 'dashed'})
                mem.append(('way', 'centerline', wc))
            if 'stop_x' in ex and min(P[c0, 0], P[c1, 0]) <= ex['stop_x'] <= max(P[c0, 0], P[c1, 0]):
                sx = ex['stop_x']
                sl = osm.way([osm.node((sx, bay_y(sx) + 0.5)), osm.node((sx, bay_y(sx) - 0.5))], {'type': 'stop_line'})
                sg = osm.way([osm.node((sx, bay_y(sx) + 0.6)), osm.node((sx, bay_y(sx) + 0.7))],
                             {'type': 'traffic_sign', 'subtype': 'stop_sign'})
                reg = osm.rel([('way', 'refers', sg), ('way', 'ref_line', sl)],
                              {'type': 'regulatory_element', 'subtype': 'traffic_sign'})
                mem.append(('relation', 'regulatory_element', reg))
            osm.rel(mem, dict(tags))
        ex['_pieces'] = len(cuts) - 1
        prev = (lid[-1], rid[-1], P[-1])
        d, _ = Stree.query(P)
        k = curvature(P)
        L_len = np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))
        report.append((name, L_len, v, d.min(), 1 / max(k[2:-2].max() if len(k) > 4 else 1e-9, 1e-9),
                       np.min(np.linalg.norm(lb - rb, axis=1)), ex['_pieces']))
    # close the loop: 5d's end points become 1a's start points
    first_l, first_r = osm.ways[0][1], osm.ways[1][1]
    for wi, (i, ids, tags) in enumerate(osm.ways):
        if ids and ids[-1] == prev[0]:
            ids[-1] = first_l[0]
        if ids and ids[-1] == prev[1]:
            ids[-1] = first_r[0]
    osm.write(args.out)
    print(f'wrote {args.out}')
    print(f'{"lanelet":22s} {"len m":>6s} {"km/h":>5s} {"wall m":>7s} {"min R":>6s} {"width":>6s} {"pieces":>6s}')
    for name, ln, v, dmin, rmin, wmin, npc in report:
        print(f'{name:22s} {ln:6.1f} {v:5.1f} {dmin:7.2f} {min(rmin, 99):6.2f} {wmin:6.2f} {npc:6d}')
    if args.plot:
        plot(S, L, args.plot)


def plot(S, L, png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(14, 16))
    ax.scatter(S[:, 0], S[:, 1], s=0.3, c='0.4')
    col = {'1': 'tab:blue', '2': 'tab:red', '3': 'tab:green', '4': 'tab:orange', '5': 'tab:purple'}
    for name, P, v, ex in L:
        P = np.asarray(P, float)
        lb, rb = ex['_bounds']
        ax.plot(lb[:, 0], lb[:, 1], ':', c=col[name[0]], lw=0.9)
        ax.plot(rb[:, 0], rb[:, 1], ':', c=col[name[0]], lw=0.9)
        ax.plot(P[:, 0], P[:, 1], '-', c=col[name[0]], lw=2)
        ax.annotate(f'{name} ({v:g})', P[len(P) // 2], fontsize=7)
    ax.plot([STOP_X, STOP_X], [bay_y(STOP_X) - 0.5, bay_y(STOP_X) + 0.5], 'k-', lw=3)
    ax.plot([-3.2, 12.3], [bay_y(-3.2) - 0.44, bay_y(12.3) - 0.44], 'r-', lw=1)
    ax.plot([X_BUMP, X_BUMP], [YT - 0.9, YT + 0.9], 'y-', lw=5)
    ax.plot(15, YL, 'g*', ms=16)
    ax.plot(X_END, YT, 'r*', ms=16)
    ax.set_aspect('equal'); ax.grid(True, lw=0.3)
    ax.set_xlim(-10, 23); ax.set_ylim(-13, 28.5)
    ax.set_xticks(range(-10, 24)); ax.set_yticks(range(-13, 29)); ax.tick_params(labelsize=7)
    fig.savefig(png, dpi=70, bbox_inches='tight')


if __name__ == '__main__':
    sys.exit(main())
