"""Static clearance check of the free-driving stops (2026-12-23): which stops two robots can use at once.

For every serving / pickup stop:
  turn   - turning circle (radius = farthest footprint point) at the spot where it turns (turn_<stop> or front_<stop>)
           vs furniture and walls
  parked - the footprint at the stop vs furniture and walls
  lane   - the footprint swept along its lane (side docks) vs furniture and walls
For every pair (A parked, B coming in): B's turning circle, B's lane and B's straight leg front -> stop vs the
footprint of a robot parked at A. Below `margin` = A blocks B -> the pair is a conflict (both ways: the robot
already at B must also get out past A). The dashboard never sends a robot to a stop that conflicts with a stop the
other robot is at, is going to or is leaving, or with the other robot's own pickup spot.
All lengths in m.
"""
import math


def _seg_d(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    dx, dy = bx - ax, by - ay
    k = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy or 1e-12)))
    return math.hypot(p[0] - ax - k * dx, p[1] - ay - k * dy)


def _in_poly(p, poly):
    x, y, inside = p[0], p[1], False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[i - 1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def poly_d(p, poly):
    """signed distance point -> polygon (< 0 inside)"""
    d = min(_seg_d(p, poly[i - 1], poly[i]) for i in range(len(poly)))
    return -d if _in_poly(p, poly) else d


def rect_d(p, r):
    dx, dy = max(r[0] - p[0], 0, p[0] - r[2]), max(r[1] - p[1], 0, p[1] - r[3])
    if dx == 0 and dy == 0:
        return -min(p[0] - r[0], r[2] - p[0], p[1] - r[1], r[3] - p[1])
    return math.hypot(dx, dy)


def placed(fp, pose):
    x, y, a = pose
    c, s = math.cos(a), math.sin(a)
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in fp]


def outline(poly, n=6):
    out = []
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i - 1], poly[i]
        out += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n)]
    return out


def check(poses, lanes, furniture, field, fp, margin=0.01):
    """poses: name -> (x, y, yaw); lanes: stop -> [[x, y, yaw], ...]; furniture: [x0, y0, x1, y1] rects;
    field (w, h). Returns (static {stop: {turn, parked, lane}}, conflicts [[a, b], ...] sorted, pairs detail)."""
    W, H = field
    rects = list(furniture) + [[-1, -1, 0, H + 1], [W, -1, W + 1, H + 1], [-1, -1, W + 1, 0], [-1, H, W + 1, H + 1]]
    R = max(math.hypot(*p) for p in fp)
    stops = [k for k in poses if k.startswith(('serve_', 'pickup_'))]
    spot = {k: poses.get('turn_' + k) or poses['front_' + k] for k in stops}
    static = {}
    for k in stops:
        s = {'turn': min(rect_d(spot[k], r) for r in rects) - R,
             'parked': min(rect_d(q, r) for q in outline(placed(fp, poses[k])) for r in rects)}
        if k in lanes:
            s['lane'] = min(rect_d(q, r) for p in lanes[k][::2] for q in outline(placed(fp, p), 3) for r in rects)
            steep = 0.0                               # how far the robot turns away from the stop heading on the S-curve
            for x0, y0, a in lanes[k]:
                t = a - lanes[k][-1][2]
                steep = max(steep, abs(math.atan2(math.sin(t), math.cos(t))))
            s['steep'] = steep
        static[k] = {n: round(v, 4) for n, v in s.items()}
    pairs, conflicts = {}, set()
    for a in stops:
        pa = outline(placed(fp, poses[a]))
        for b in stops:
            if a == b or (a.startswith('pickup') and b.startswith('pickup')):
                continue
            turn = min(math.hypot(q[0] - spot[b][0], q[1] - spot[b][1]) for q in pa) - R
            if b in lanes:
                sweep = lanes[b][::3]
            else:
                f, s = poses['front_' + b], poses[b]
                sweep = [(f[0] + (s[0] - f[0]) * i / 10, f[1] + (s[1] - f[1]) * i / 10, s[2]) for i in range(11)]
            leg = min(poly_d(q, placed(fp, p)) for p in sweep for q in pa)
            if min(turn, leg) < margin:
                pairs[f'{a} {b}'] = [round(turn, 4), round(leg, 4)]
                conflicts.add(tuple(sorted((a, b))))
    return static, [list(c) for c in sorted(conflicts)], pairs
