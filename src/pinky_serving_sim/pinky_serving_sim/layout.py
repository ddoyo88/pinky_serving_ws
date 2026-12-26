"""Cafe layout (config/cafe_layout.yaml, mm) -> boxes, floor markers and robot poses in metres.

Map frame = field frame: origin at the inner bottom-left corner of the field, x right, y up.
"""
import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

PKG_DIR = Path(__file__).resolve().parents[1]          # src/pinky_serving_sim
LAYOUT = PKG_DIR / 'config' / 'cafe_layout.yaml'

CARDBOARD = (0.72, 0.55, 0.36)
CHAIR = (0.85, 0.70, 0.50)
BACKREST = (0.62, 0.45, 0.28)
WALL = (0.92, 0.92, 0.90)
PINK = (1.00, 0.45, 0.70)


@dataclass
class Box:
    name: str
    center: tuple          # (x, y, z) m
    size: tuple            # full size (x, y, z) m
    color: tuple
    collide: bool = True   # False = floor marking (seen by camera only, not lidar)
    alpha: float = 1.0
    kind: str = 'box'      # 'box' or 'cylinder' (size = (d, d, h))
    yaw: float = 0.0       # rad about z (floor markings: tilted pickup zones, 2026-12-23)


@dataclass
class Layout:
    field: tuple
    boxes: list = field(default_factory=list)
    poses: dict = field(default_factory=dict)    # name -> (x, y, yaw) of base_footprint, m / rad
    tables: dict = field(default_factory=dict)   # name -> (x, y) table centre, m
    serves: dict = field(default_factory=dict)   # serving stop -> table (serve_T2, serve_T2_up: T2 from either aisle)
    routes: dict = field(default_factory=dict)   # serve pose -> loop poses to leave by the other aisle
    exits: dict = field(default_factory=dict)    # serve pose -> U-turn exit (back-up, inner path, outer path via the pocket)
    loop_margin: float = 0.0                     # corner clearance (wall and chairs), m
    west_margin: float = 0.0                     # turning room at the loop's west end (chairs, wall), m
    yield_spots: dict = field(default_factory=dict)  # name -> pocket by an east-row table (traffic: give way there)
    lanes: dict = field(default_factory=dict)        # one-robot sections (aisles, east passage): [x0, y0, x1, y1]
    oneway: dict = field(default_factory=dict)       # loop.mode oneway: {'path': [[x, y, yaw]...], 'stops': {pose: index}, ...}
    ring: dict = field(default_factory=dict)         # loop.mode ring: two-way loop (ring_loop)
    free: dict = field(default_factory=dict)         # loop.mode free: own pickup per robot, Nav2 plans every trip (free_layout)
    raw: dict = field(default_factory=dict)


def mm(v):
    return v / 1000.0


def load(path=LAYOUT):
    c = yaml.safe_load(Path(path).read_text())
    fw, fh = map(mm, c['field']['size'])
    wh, wt = mm(c['field']['wall_height']), mm(c['field']['wall_thickness'])
    out = Layout(field=(fw, fh), raw=c)
    b = out.boxes

    # walls: outside the inner floor so the floor stays exactly field.size
    b += [Box('wall_south', (fw / 2, -wt / 2, wh / 2), (fw + 2 * wt, wt, wh), WALL),
          Box('wall_north', (fw / 2, fh + wt / 2, wh / 2), (fw + 2 * wt, wt, wh), WALL),
          Box('wall_west', (-wt / 2, fh / 2, wh / 2), (wt, fh, wh), WALL),
          Box('wall_east', (fw + wt / 2, fh / 2, wh / 2), (wt, fh, wh), WALL)]

    f = c['furniture']
    tx, ty, tz = map(mm, f['table']['size'])
    chairs = 'chair_seat' in f                    # no chair_seat = tables only (real cafe 2026-12-19)
    if chairs:
        sx, sy, sz = map(mm, f['chair_seat']['size'])
        bt, bh = mm(f['chair_back']['thickness']), mm(f['chair_back']['height'])
        gap = mm(f['chair_gap'])
    else:
        sx = gap = 0.0

    r = c['robot']
    tb = tray_box(c)
    tray_off, tray_x, tray_y = tb['x'], tb['length'], tb['width']
    serve_gap = mm(r['serve_gap'])

    oneway = c.get('loop', {}).get('mode') == 'oneway'
    ring = c.get('loop', {}).get('mode') == 'ring'
    free = c.get('loop', {}).get('mode') == 'free'
    for name, t in c['tables'].items():
        cx, cy = map(mm, t['center'])
        out.tables[name] = (cx, cy)
        b.append(Box(f'{name}_table', (cx, cy, tz / 2), (tx, ty, tz), CARDBOARD))
        ch = f.get('chair')                           # 의자 (2026-12-22): 좌판 10 × 10, 다리 4, 등받이 꼭대기 15 cm — chairs: x 좌우 · y 위아래 · up / down / west / east 하나
        if ch and t.get('chairs'):
            cw_, cd_ = map(mm, ch['size'][:2])
            top = mm(ch['size'][2])                   # 등받이 꼭대기 높이
            cg = mm(t.get('chair_gap', ch.get('gap', 0)))  # 테이블별 chair_gap (mm) 이 있으면 그것
            gaps = t.get('chair_gaps')               # 의자마다 간격 [의자 0, 의자 1] (mm, 실측 2026-12-26)
            sh, st = mm(ch.get('seat_height', 75)), mm(ch.get('seat_thickness', 10))
            lg, bk = mm(ch.get('leg', 10)), mm(ch.get('back', 10))
            sides = {'x': ((0, -1), (1, 1)), 'y': ((0, -1), (1, 1)), 'up': ((0, 1),), 'down': ((0, -1),),
                     'west': ((0, -1),), 'east': ((0, 1),)}[t['chairs']]
            for k, d in sides:                        # up / down / west / east: 1인 테이블, 의자 하나
                along_x = t['chairs'] in ('x', 'west', 'east')
                g = mm(gaps[k]) if gaps else cg
                if along_x:
                    px, py = cx + d * (tx / 2 + g + cw_ / 2), cy
                else:
                    px, py = cx, cy + d * (ty / 2 + g + cd_ / 2)
                n = f'{name}_chair{k}'
                b.append(Box(f'{n}_seat', (px, py, sh - st / 2), (cw_, cd_, st), CHAIR))
                for i, (lx, ly) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
                    b.append(Box(f'{n}_leg{i}', (px + lx * (cw_ - lg) / 2, py + ly * (cd_ - lg) / 2, (sh - st) / 2),
                                 (lg, lg, sh - st), BACKREST))
                # 등받이: 테이블 반대쪽(바깥) 가장자리, 좌판 위 ~ 꼭대기
                if along_x:
                    bc, bs = (px + d * (cw_ - bk) / 2, py), (bk, cd_)
                else:
                    bc, bs = (px, py + d * (cd_ - bk) / 2), (cw_, bk)
                b.append(Box(f'{n}_back', (bc[0], bc[1], (sh + top) / 2), (bs[0], bs[1], top - sh), BACKREST))
        if oneway or ring or free:
            continue                                  # serving stops on the loop: oneway_loop() / ring_loop()
        for side, d in ((('L', -1), ('R', 1)) if chairs else ()):
            seat_x = cx + d * (tx / 2 + gap + sx / 2)
            b.append(Box(f'{name}_chair{side}_seat', (seat_x, cy, sz / 2), (sx, sy, sz), CHAIR))
            back_x = cx + d * (tx / 2 + gap + sx - bt / 2)        # outer face of the seat
            b.append(Box(f'{name}_chair{side}_back', (back_x, cy, bh / 2), (bt, sy, bh), BACKREST))
        # serving stop: robot drives along x (yaw 0), tray (behind the body) centred on the table,
        # tray side edge serve_gap from the table face
        # serve_side: one side, or a list (the middle row can be served from either aisle): the first is
        # serve_<T>, the others serve_<T>_<side>
        sides = t['serve_side'] if isinstance(t['serve_side'], list) else [t['serve_side']]
        for i, side in enumerate(sides):
            s = 1 if side == 'up' else -1
            y = cy + s * (ty / 2 + serve_gap + tray_y / 2)
            x = cx - tray_off
            stop = f'serve_{name}' if i == 0 else f'serve_{name}_{side}'
            out.poses[stop] = (x, y, 0.0)
            out.serves[stop] = name
            b.append(Box(f'{name}_serve_mark' + ('' if i == 0 else f'_{side}'), (cx, y, 0.001),
                         (tray_x, tray_y, 0.002), PINK, collide=False, alpha=0.8))

    z = c['zones']
    for name in z:
        x0, y0, x1, y1 = map(mm, z[name]['rect'])
        b.append(Box(f'zone_{name}', ((x0 + x1) / 2, (y0 + y1) / 2, 0.0005), (x1 - x0, y1 - y0, 0.001),
                     tuple(z[name]['color']), collide=False, alpha=0.6, yaw=math.radians(z[name].get('yaw', 0))))
    if free:
        free_layout(out, c)
    elif ring:
        ring_loop(out, c)
    elif oneway:
        oneway_loop(out, c)
    else:
        loop_routes(out, c, tx, gap + sx)

    # pickup_*: parked facing east, tray rear wall_gap from the west wall (under the arm)
    foot_back = -tray_off + tray_x / 2            # base -> tray rear edge
    for name in sorted(n for n in z if n.startswith('pickup') and not oneway and not ring and not free):      # one parking spot per robot
        wx0, wy0, wx1, wy1 = map(mm, z[name]['rect'])
        out.poses[name] = (wx0 + mm(r['wall_gap']) + foot_back, (wy0 + wy1) / 2, 0.0)

    a = c['doosan_arm']
    ax, ay, ar = mm(a['base'][0]), mm(a['base'][1]), mm(a['radius'])
    grey = (0.80, 0.82, 0.85)
    b += [Box('doosan_base', (ax, ay, 0.06), (2 * ar, 2 * ar, 0.12), grey, collide=False, kind='cylinder'),
          Box('doosan_link1', (ax, ay, 0.30), (0.09, 0.09, 0.36), grey, collide=False, kind='cylinder'),
          Box('doosan_link2', (ax + 0.12, ay, 0.48), (0.30, 0.07, 0.07), grey, collide=False),
          Box('doosan_gripper', (ax + 0.27, ay, 0.42), (0.04, 0.06, 0.12), (0.2, 0.3, 0.6), collide=False)]
    return out


def oneway_loop(out, c):
    """One-way loop (2026-12-19): the pickup zone is a vertical lane by the west wall under the arm, the waiting
    zone right above it. Robots face south there. Loaded, a robot drives down, turns east into the lower aisle,
    U-turns up round the middle row's east table, comes back west along the upper aisle and turns down into the
    waiting zone; from there it moves down into the pickup zone when that is free. Every trip is the same loop
    (no reversing, no spinning, no passing) — two robots just keep a gap along it (pinky_dashboard traffic).

    Serving stops: on the loop where the tray (behind the body) is beside the table — lower aisle (driving east)
    for tables with aisle 'lo', upper aisle (driving west) for 'hi'. The tray sits between two rows there, so one
    stop serves the table on either side (e.g. T2 and T3)."""
    L = c['loop']
    ty = mm(c['furniture']['table']['size'][1])
    rows = sorted({cy for _, cy in out.tables.values()})
    lo, mid, hi = rows
    alo, ahi = ((lo + ty / 2) + (mid - ty / 2)) / 2, ((mid + ty / 2) + (hi - ty / 2)) / 2
    xw, rc, R, xc = mm(L['lane_x']), mm(L['corner_radius']), mm(L['uturn_radius']), mm(L['uturn_x'])
    fp = footprint(c)
    front, rear = max(p[0] for p in fp), -min(p[0] for p in fp)
    y_pick = alo + rc                                     # pickup pose: end of the straight down, cup holder under the arm
    y_wait = y_pick + rear + front + mm(L.get('queue_gap', 40))
    step = 0.02
    pts = []

    def line(a, b):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d < 1e-6:
            return
        n, yaw = max(1, round(d / step)), math.atan2(b[1] - a[1], b[0] - a[0])
        pts.extend((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, yaw) for k in range(n))

    def arc(cx, cy, r, a0, a1):                           # counter-clockwise (a1 > a0)
        n = max(2, round((a1 - a0) * r / step))
        for k in range(n):
            a = a0 + (a1 - a0) * k / n
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a), math.atan2(math.sin(a + math.pi / 2), math.cos(a + math.pi / 2))))

    line((xw, y_pick), (xw, alo + rc))                    # (zero length: the pickup pose is where the corner starts)
    arc(xw + rc, alo + rc, rc, math.pi, 1.5 * math.pi)    # down -> east
    line((xw + rc, alo), (xc, alo))                       # lower aisle
    arc(xc, mid, R, -math.pi / 2, math.pi / 2)            # U-turn up round the middle row's east end
    line((xc, ahi), (xw + rc, ahi))                       # upper aisle
    arc(xw + rc, ahi - rc, rc, math.pi / 2, math.pi)      # west -> down
    line((xw, ahi - rc), (xw, y_wait))                    # (zero length when the waiting pose is at the corner's end)
    line((xw, y_wait), (xw, y_pick))                      # waiting zone -> pickup zone
    path = [[round(x, 4), round(y, 4), round(yaw, 4)] for x, y, yaw in pts]
    out.poses['pickup_1'] = (xw, y_pick, -math.pi / 2)
    out.poses['wait_1'] = (xw, y_wait, -math.pi / 2)

    def index(x, y, yaw):
        return min(range(len(path)), key=lambda i: math.hypot(path[i][0] - x, path[i][1] - y)
                   + (1.0 if abs(math.atan2(math.sin(path[i][2] - yaw), math.cos(path[i][2] - yaw))) > 0.6 else 0.0))

    stops = {'pickup_1': 0, 'wait_1': index(xw, y_wait, -math.pi / 2)}
    tb = tray_box(c)
    marks = set()

    def tray(i):                                          # cup holder centre at path point i
        x, y, yaw = path[i]
        return x + math.cos(yaw) * tb['x'], y + math.sin(yaw) * tb['x']

    # where each table can be served from: lo = lower aisle + U-turn's lower half, hi = U-turn's upper half +
    # upper aisle, uturn = the U-turn (a table by the east wall). Never the pickup / waiting lane.
    part = {'lo': lambda x, y: x > xw + rc - 1e-6 and y < mid - 1e-6,
            'hi': lambda x, y: x > xw + rc - 1e-6 and y > mid + 1e-6,
            'uturn': lambda x, y: x >= xc - 1e-6}
    for name, t in c['tables'].items():
        cx, cy = out.tables[name]
        ok = part[t.get('aisle', 'lo')]
        k = min((i for i, (x, y, _) in enumerate(path) if ok(x, y)),
                key=lambda i: math.hypot(tray(i)[0] - cx, tray(i)[1] - cy))   # cup holder as close to the table as the loop allows
        x, y, yaw = path[k]
        out.poses[f'serve_{name}'] = (x, y, yaw)
        out.serves[f'serve_{name}'] = name
        stops[f'serve_{name}'] = k
        tx, ty_ = tray(k)
        if (round(tx, 3), round(ty_, 3)) not in marks:
            marks.add((round(tx, 3), round(ty_, 3)))
            out.boxes.append(Box(f'{name}_serve_mark', (tx, ty_, 0.001), (tb['length'], tb['width'], 0.002),
                                 PINK, collide=False, alpha=0.8))
    yz = c.get('zones', {}).get('yield_1')
    side = None
    if yz:                                                # 양보존: spur off the lower aisle, back onto the upper one
        x0, y0, x1, y1 = (mm(v) for v in yz['rect'])
        px = (x0 + x1) / 2
        py = (alo + ahi) / 2 + (rear - front) / 2         # footprint centred between the two aisles
        out.poses['yield_1'] = (px, py, math.pi / 2)
        n0 = len(pts)
        ry = mm(L.get('yield_radius', 190))               # wider than the lane corners: the cup holder swings toward T3
        arc(px - ry, alo + ry, ry, -math.pi / 2, 0)       # east -> north
        line((px, alo + ry), (px, py))
        spur_in = [[round(x, 4), round(y, 4), round(a, 4)] for x, y, a in pts[n0:]] + [[round(px, 4), round(py, 4), round(math.pi / 2, 4)]]
        del pts[n0:]
        line((px, py), (px, ahi - rc))
        arc(px - rc, ahi - rc, rc, 0, math.pi / 2)        # north -> west
        spur_out = [[round(x, 4), round(y, 4), round(a, 4)] for x, y, a in pts[n0:]]
        del pts[n0:]
        side = {'pose': [round(px, 4), round(py, 4), round(math.pi / 2, 4)], 'in': spur_in, 'out': spur_out,
                'from': index(px - ry, alo, 0.0), 'to': index(px - rc, ahi, math.pi)}
    seg = [0.0]
    for a, b in zip(path, path[1:]):
        seg.append(seg[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    length = seg[-1] + math.hypot(path[0][0] - path[-1][0], path[0][1] - path[-1][1])
    out.oneway = {'path': path, 'stops': dict(sorted(stops.items(), key=lambda kv: kv[1])),
                  's': {n: round(seg[k], 3) for n, k in stops.items()}, 'length': round(length, 3),
                  'aisles': [round(alo, 4), round(ahi, 4)]}
    if side:
        out.oneway['yield'] = {'yield_1': side}


def free_layout(out, c):
    """Free driving (loop.mode free, 2026-12-22): no fixed loop, no bay. Each robot has its own pickup spot by the west wall
    under the arm (서빙1 -> pickup_1, 서빙2 -> pickup_2), parked facing east, backed in (cup holder toward the arm); it waits
    there too. Nav2 drives the open middle (the other robot is an obstacle); the last bit into a table or the pickup spot
    is a straight back-up.

    serve: between, with: <other table> (two tables one above the other, e.g. T3 · T4): backed in facing west between
    them, cup holder at the midpoint of the two table centres; both tables share this stop. Front pose between_back_in
    further west.

    Serving stop (serve: down / up / west = the side of the table the robot stands on): facing away from the table, cup
    holder (behind the body) centred on the table, its rear edge serve_gap from the table face. front_serve_<T> is back_in
    further out on the same heading: Nav2 goes there, turns, then the robot backs straight in."""
    L, r = c['loop'], c['robot']
    tb = tray_box(c)
    tx, ty = (mm(v) for v in c['furniture']['table']['size'][:2])
    g, back = mm(L.get('serve_gap', 20)), mm(L.get('back_in', 150))
    rear = -tb['x'] + tb['length'] / 2                # base -> cup holder rear edge
    heading = {'down': -math.pi / 2, 'up': math.pi / 2, 'west': math.pi, 'east': 0.0, 'north': math.pi / 2, 'south': -math.pi / 2}
    lanes = {}
    fp = footprint(c)
    f0, r0, w0 = max(p[0] for p in fp), min(p[0] for p in fp), 2 * max(abs(p[1]) for p in fp)

    def robot_mark(name, bx, by, yaw):
        # floor mark where the drink is put down: the cup holder (tray) only, turned with the robot
        # (2026-12-23 사용자: 분홍 = 트레이 놓이는 자리만, 가로 · 세로는 로봇 방향 그대로)
        k = tb['x']
        out.boxes.append(Box(f'{name}_serve_mark', (bx + k * math.cos(yaw), by + k * math.sin(yaw), 0.001),
                             (tb['length'], tb['width'], 0.002), PINK, collide=False, alpha=0.8, yaw=yaw))

    body_hw = mm(r['body']['width']) / 2
    normal = {'down': (0, -1), 'up': (0, 1), 'west': (-1, 0), 'east': (1, 0)}

    def make_lane(stop, turn, front, base, yaw, into):
        """turn_<stop> (open floor, the robot turns to yaw there) -> S-curve (straight along yaw, smooth step across)
        -> front -> straight on to the stop. Heading along it = the path tangent (+ pi when backing, into = 1)."""
        (tx_, ty_), (fx, fy), (bx, by) = turn, front, base
        ux, uy = round(math.cos(yaw), 9), round(math.sin(yaw), 9)
        out.poses[f'turn_{stop}'] = (round(tx_, 4), round(ty_, 4), round(yaw, 4))
        along = (fx - tx_) * ux + (fy - ty_) * uy
        n = max(2, int(abs(along) / 0.01))
        lane = []
        for i in range(n + 1):
            k = i / n
            sm = 3 * k * k - 2 * k ** 3
            lane.append([tx_ + ux * along * k + (fx - tx_ - ux * along) * sm,
                         ty_ + uy * along * k + (fy - ty_ - uy * along) * sm, yaw])
        m = max(2, int(math.hypot(bx - fx, by - fy) / 0.01))
        lane += [[fx + (bx - fx) * i / m, fy + (by - fy) * i / m, yaw] for i in range(1, m + 1)]
        for i in range(len(lane)):
            a_, b_ = lane[max(i - 1, 0)], lane[min(i + 1, len(lane) - 1)]
            mv = math.atan2(b_[1] - a_[1], b_[0] - a_[0]) + (math.pi if into == 1 else 0.0)
            lane[i][2] = math.atan2(math.sin(mv), math.cos(mv))
        lane[0][2] = lane[-1][2] = yaw
        lanes[stop] = [[round(v, 4) for v in q] for q in lane]

    def side_dock(mark, stop, t, side, cx, cy, table=None):
        """Robot along a table face (dock: side): its body side serve_gap from the face, cup holder centred on the
        table, heading `face` (along the face). The aisle by the face is too narrow to turn in (turn circle Ø320):
        the robot turns to that heading at turn_<stop> in the open middle (lane_shift off the aisle line, lane_len
        along it, or `turn` [x, y] mm), follows an S-curve into the aisle and goes straight on to the stop (lanes);
        it leaves by the same lane backwards. enter: forward (from behind) / back (backs in from ahead)."""
        yaw = heading[t.get('face', 'east')]
        ux, uy = round(math.cos(yaw), 9), round(math.sin(yaw), 9)
        nx, ny = normal[side]
        half = ty / 2 if side in ('down', 'up') else tx / 2
        d = half + mm(t.get('gap', L.get('side_gap', 20))) + body_hw   # 가로 자리 옆 간격 (2026-12-23: 40, 20은 테이블에 닿음)
        bx, by = cx + nx * d - ux * tb['x'], cy + ny * d - uy * tb['x']
        back_s = mm(t.get('side_in', L.get('side_in', 150)))
        into = -1 if t.get('enter', 'forward') == 'forward' else 1
        fx, fy = bx + into * ux * back_s, by + into * uy * back_s
        out.poses[stop] = (round(bx, 4), round(by, 4), round(yaw, 4))
        out.poses[f'front_{stop}'] = (round(fx, 4), round(fy, 4), round(yaw, 4))
        ll, sh = mm(L.get('lane_len', 300)), mm(L.get('lane_shift', 130))
        tx_, ty_ = fx + into * ux * ll + nx * sh, fy + into * uy * ll + ny * sh
        if 'turn' in t:
            tx_, ty_ = (mm(v) for v in t['turn'])
        make_lane(stop, (tx_, ty_), (fx, fy), (bx, by), yaw, into)
        out.serves[stop] = table or mark
        robot_mark(mark, bx, by, yaw)

    def back_in(mark, stop, t, cx, cy, table):
        """Robot square to a table face (serve: down / up / west / east), backed straight in from front_<stop>."""
        side = t.get('serve', 'down')
        yaw = heading[side]
        ux, uy = round(math.cos(yaw), 9), round(math.sin(yaw), 9)      # robot faces away from the table
        half = ty / 2 if side in ('down', 'up') else tx / 2
        d = half + g + rear                           # table centre -> base along the heading
        bx, by = cx + ux * d, cy + uy * d
        bk = mm(t['back_in']) if 'back_in' in t else back
        out.poses[stop] = (round(bx, 4), round(by, 4), round(yaw, 4))
        out.poses[f'front_{stop}'] = (round(bx + ux * bk, 4), round(by + uy * bk, 4), round(yaw, 4))
        if 'turn' in t:                               # turn on open floor away from the rows, gentle lane back to front (2026-12-24)
            make_lane(stop, tuple(mm(v) for v in t['turn']), (bx + ux * bk, by + uy * bk), (bx, by), yaw, 1)
        out.serves[stop] = table
        robot_mark(mark, bx, by, yaw)

    def place(mark, stop, t, cx, cy, table):
        if t.get('dock') == 'side':                   # 옆면을 따라 섬 (S자 길로 들어감)
            side_dock(mark, stop, t, t.get('serve', 'down'), cx, cy, table)
        else:                                         # 면에 수직으로 후진
            back_in(mark, stop, t, cx, cy, table)

    for name, t in c['tables'].items():
        cx, cy = out.tables[name]
        side = t.get('serve', 'down')
        if side == 'between':                         # 두 테이블 사이 (T3 · T4): 서쪽 보고 후진, 컵 홀더를 둘 사이 정가운데
            ox, oy = out.tables.get(t['with']) or tuple(map(mm, c['tables'][t['with']]['center']))
            mx, my = (cx + ox) / 2, (cy + oy) / 2
            bx = mx + tb['x']                         # facing west: the cup holder (behind) is east of the base
            db = mm(L.get('between_back_in', L.get('back_in', 150)))
            out.poses[f'serve_{name}'] = (round(bx, 4), round(my, 4), round(math.pi, 4))
            out.poses[f'front_serve_{name}'] = (round(bx - db, 4), round(my, 4), round(math.pi, 4))
            out.serves[f'serve_{name}'] = name
            mark = f"{min(name, t['with'])}_{max(name, t['with'])}_serve_mark"
            if not any(bb.name == mark for bb in out.boxes):
                out.boxes.append(Box(mark, (mx, my, 0.001), (tb['length'], tb['width'], 0.002), PINK, collide=False, alpha=0.8))
            continue
        if t.get('alt'):                              # 자리 두 개 (2026-12-23): 가로(동서) · 세로(남북), 대시보드가 상황 따라 고름
            place(f'{name}_v', f'serve_{name}_v', t['alt'], cx, cy, name)
        place(name, f'serve_{name}', t, cx, cy, name)
    pb = mm(L.get('pickup_back_in', L.get('back_in', 150)))
    for name, z in c['zones'].items():
        if name.startswith('pickup'):
            x0, y0, x1, y1 = (mm(v) for v in z['rect'])
            # zone yaw (deg, 2026-12-23): the rect turned about its centre; the robot faces along the zone's +x,
            # cup holder wall_gap from the zone's -x end (toward the arm)
            a = math.radians(z.get('yaw', 0))
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            lx = -(x1 - x0) / 2 + mm(r['wall_gap']) + rear
            px, py = cx + lx * math.cos(a), cy + lx * math.sin(a)
            out.poses[name] = (round(px, 4), round(py, 4), round(a, 4))
            out.poses[f'front_{name}'] = (round(px + pb * math.cos(a), 4), round(py + pb * math.sin(a), 4), round(a, 4))
    out.free = {'pickups': sorted(n for n in c['zones'] if n.startswith('pickup')), 'back_in': back, 'pickup_back_in': pb,
                'lanes': lanes, 'conflicts': [list(p) for p in c['loop'].get('conflicts', [])],
                # pairs that clash only while both robots drive (one standing at its stop is fine) — the dashboard
                # waits only if the other robot is on its way to / back from that stop (2026-12-26 real T4 x T5)
                'moving_conflicts': [list(p) for p in c['loop'].get('moving_conflicts', [])],
                # use: alt -> the dashboard always takes the second stop (사용자 2026-12-26: T2 · T5 back in, T3 · T4 side)
                'fixed': {n: f'serve_{n}_v' for n, t in c['tables'].items() if t.get('use') == 'alt' and t.get('alt')}}


def _pts():
    """path builder: line / arc (either direction), 2 cm steps, [x, y, yaw]"""
    pts = []
    step = 0.02

    def line(a, b, yaw=None):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d < 1e-6:
            return
        n = max(1, round(d / step))
        h = math.atan2(b[1] - a[1], b[0] - a[0]) if yaw is None else yaw
        pts.extend([a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, h] for k in range(n))

    def arc(cx, cy, r, a0, a1):                       # a1 > a0: counter-clockwise, a1 < a0: clockwise
        n = max(2, round(abs(a1 - a0) * r / step))
        s = 1 if a1 > a0 else -1
        for k in range(n):
            a = a0 + (a1 - a0) * k / n
            pts.append([cx + r * math.cos(a), cy + r * math.sin(a), math.atan2(math.sin(a + s * math.pi / 2), math.cos(a + s * math.pi / 2))])

    def end(p):
        pts.append(list(p))
    return pts, line, arc, end


def ring_loop(out, c):
    """Two-way loop (2026-12-22): the pickup spot faces east under the arm (backed in, cup holder to the wall),
    so a robot leaves straight up (S-curve to the upper aisle, eastwards) or down (to the lower aisle). Every trip
    is a whole round: cw = up, upper aisle east, U-turn down round the middle (T5), lower aisle west, back to the
    lower waiting spot (below the pickup, facing north); ccw = down, lower aisle east, U-turn up, upper aisle west,
    upper waiting spot (above the pickup, facing south). From a waiting spot: forward arc to face east, then back
    into the pickup spot. Passing: the bay inside the U-turn (양보존) — a robot that would meet the other one
    head-on in the next aisle turns in from its aisle and waits there, then comes out into the other aisle.
    Sections (for the traffic rules): wu / wl = west ends (upper / lower), ua / la = aisles, u = U-turn."""
    L = c['loop']
    ty = mm(c['furniture']['table']['size'][1])
    rows = sorted({cy for _, cy in out.tables.values() if cy < out.field[1] - 1e-6})
    lo_row, hi_row = min(cy for _, cy in out.tables.values()), max(cy for _, cy in out.tables.values())
    mid = mm(c['doosan_arm']['base'][1])
    alo = ((lo_row + ty / 2) + (mid - ty / 2)) / 2
    ahi = ((mid + ty / 2) + (hi_row - ty / 2)) / 2
    fp = footprint(c)
    front, rear = max(p[0] for p in fp), -min(p[0] for p in fp)
    px = mm(L['pickup_x'])                               # pickup spot: x of the robot, y = arm, facing east
    py = mid
    rs = (ahi - py) / 2                                  # exit S-curve radius (two quarter circles)
    xw = px + 2 * rs                                     # aisles start here (west end of the sections ua / la)
    xc, R = mm(L['uturn_x']), (ahi - alo) / 2
    ra = mm(L['arrive_radius'])                          # aisle -> waiting spot: arc, then back into the corner
    wx, wb = mm(L['wait_x']), mm(L['wait_back'])
    wait_hi = (wx, ahi - ra + wb, -math.pi / 2)          # out of the swing of the cup holder of a robot leaving
    wait_lo = (wx, alo + ra - wb, math.pi / 2)           # the pickup spot (it turns close to the wall)
    re = wait_hi[1] - py                                 # waiting spot -> facing east (arc), then back in
    ry, rx = mm(L['bay_radius']), mm(L['bay_exit_radius'])
    bay_n = (xc, mid + (rear - front) / 2, math.pi / 2)  # facing north (in from the lower aisle)
    bay_s = (xc, mid - (rear - front) / 2, -math.pi / 2)  # facing south (in from the upper aisle)

    def trip(cw):
        pts, line, arc, end = _pts()
        sec = []
        mark = lambda name: sec.append([name, len(pts)])
        s = 1 if cw else -1                               # +1: up first
        y1, y2 = (ahi, alo) if cw else (alo, ahi)
        mark('wu' if cw else 'wl')
        if cw:
            arc(px, py + rs, rs, -math.pi / 2, 0)         # east -> north
            arc(px + 2 * rs, py + rs, rs, math.pi, math.pi / 2)   # north -> east
        else:
            arc(px, py - rs, rs, math.pi / 2, 0)          # east -> south
            arc(px + 2 * rs, py - rs, rs, math.pi, 1.5 * math.pi)  # south -> east
        mark('ua' if cw else 'la')
        line((xw, y1), (xc, y1))
        mark('u')
        if cw:
            arc(xc, mid, R, math.pi / 2, -math.pi / 2)    # clockwise, round the bay
        else:
            arc(xc, mid, R, -math.pi / 2, math.pi / 2)
        mark('la' if cw else 'ua')
        line((xc, y2), (xw, y2))
        mark('wl' if cw else 'wu')
        line((xw, y2), (wx + ra, y2))
        if cw:
            arc(wx + ra, alo + ra, ra, -math.pi / 2, -math.pi)   # west -> north
            end((wx, alo + ra, math.pi / 2))
        else:
            arc(wx + ra, ahi - ra, ra, math.pi / 2, math.pi)     # west -> south
            end((wx, ahi - ra, -math.pi / 2))
        path = [[round(v, 4) for v in p] for p in pts]
        w = wait_lo if cw else wait_hi                    # then backwards into the waiting spot (still facing the same way)
        back = [[round(wx, 4), round(path[-1][1] + (w[1] - path[-1][1]) * k / 8, 4), round(w[2], 4)] for k in range(9)]
        return path, sec, back

    def enter(hi):
        pts, line, arc, end = _pts()
        w = wait_hi if hi else wait_lo
        if hi:
            arc(wx + re, w[1], re, math.pi, 1.5 * math.pi)       # south -> east
        else:
            arc(wx + re, w[1], re, math.pi, 0.5 * math.pi)       # north -> east
        end((wx + re, py, 0.0))
        fwd = [[round(v, 4) for v in p] for p in pts]
        x0 = wx + re
        rev = [[round(x0 + (px - x0) * k / 10, 4), round(py, 4), 0.0] for k in range(11)]   # backwards, facing east
        return {'fwd': fwd, 'rev': rev}

    def bay(cw):
        """from the end of this trip's first aisle into the bay, and out into the second aisle"""
        pin, line, arc, end = _pts()
        if cw:                                            # upper aisle east -> turn right (south)
            arc(xc - ry, ahi - ry, ry, math.pi / 2, 0)
            line((xc, ahi - ry), bay_s[:2])
            end(bay_s)
        else:
            arc(xc - ry, alo + ry, ry, -math.pi / 2, 0)
            line((xc, alo + ry), bay_n[:2])
            end(bay_n)
        pout, line, arc, end = _pts()
        if cw:                                            # out south, turn right (west) into the lower aisle
            line(bay_s[:2], (xc, alo + rx))
            arc(xc - rx, alo + rx, rx, 0, -math.pi / 2)
            end((xc - rx, alo, math.pi))
        else:
            line(bay_n[:2], (xc, ahi - rx))
            arc(xc - rx, ahi - rx, rx, 0, math.pi / 2)
            end((xc - rx, ahi, math.pi))
        r4 = lambda q: [[round(v, 4) for v in p] for p in q]
        return {'in': r4(pin), 'out': r4(pout), 'park': [round(v, 4) for v in (bay_s if cw else bay_n)],
                'branch_x': round(xc - ry, 4), 'join_x': round(xc - rx, 4)}

    tb = tray_box(c)
    data = {'pickup': [round(px, 4), round(py, 4), 0.0], 'wait_hi': [round(v, 4) for v in wait_hi],
            'wait_lo': [round(v, 4) for v in wait_lo], 'aisles': [round(alo, 4), round(ahi, 4)],
            'west_x': round(xw, 4), 'uturn': [round(xc, 4), round(mid, 4), round(R, 4)], 'trips': {},
            'enter': {'hi': enter(True), 'lo': enter(False)}}
    out.poses['pickup_1'] = (px, py, 0.0)
    out.poses['wait_hi'] = wait_hi
    out.poses['wait_lo'] = wait_lo
    out.poses['bay_n'] = bay_n
    out.poses['bay_s'] = bay_s
    marks = set()
    for name, cw in (('cw', True), ('ccw', False)):
        path, sec, back = trip(cw)
        b = bay(cw)
        b['branch'] = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - b['branch_x'], path[i][1] - (ahi if cw else alo)))
        b['join'] = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - b['join_x'], path[i][1] - (alo if cw else ahi))
                        + (1.0 if abs(path[i][2] - math.pi) > 0.3 else 0.0))
        tray = lambda i: (path[i][0] + math.cos(path[i][2]) * tb['x'], path[i][1] + math.sin(path[i][2]) * tb['x'])
        span = {k: (i0, (sec[j + 1][1] if j + 1 < len(sec) else len(path))) for j, (k, i0) in enumerate(sec)}
        stops = {}
        for tname, t in c['tables'].items():
            cx, cy = out.tables[tname]
            side = t.get('aisle', 'lo')
            part = {'lo': ('la', 'u'), 'hi': ('ua', 'u'), 'uturn': ('u',)}[side]
            cand = [i for k in part for i in range(*span[k])
                    if k != 'u' or side == 'uturn' or (path[i][1] < mid) == (side == 'lo')]
            k = min(cand, key=lambda i: math.hypot(tray(i)[0] - cx, tray(i)[1] - cy))
            stops[f'serve_{tname}'] = k
            tx_, ty_ = tray(k)
            key = (round(tx_, 2), round(ty_, 2))
            if key not in marks:
                marks.add(key)
                out.boxes.append(Box(f'{tname}_serve_mark_{name}', (tx_, ty_, 0.001), (0.03, 0.03, 0.002), PINK,
                                     collide=False, alpha=0.9))
        seg = [0.0]
        for p0, p1 in zip(path, path[1:]):
            seg.append(seg[-1] + math.hypot(p1[0] - p0[0], p1[1] - p0[1]))
        data['trips'][name] = {'path': path, 'sections': sec, 'stops': stops, 'bay': b, 'back': back,
                               's': [round(v, 3) for v in seg], 'length': round(seg[-1], 3)}
    out.ring = data


def loop_routes(out, c, table_x, chair_out):
    """Corner points of the loop and the exit route for every serving stop.

    Rows = tables with the same y; the two aisles lie between consecutive rows. The middle row's
    east end (outer chair face) to the east wall is the vertical passage joining them. The corner x
    is midway between "room to spin next to the wall" and "room to pass the middle-row chairs".
    Exit = [straight ahead past the table's chairs, corner of this aisle, corner of the other aisle,
    west end of the other aisle].
    The west end stays east of the pickup zones (its turn circle does not reach them).
    """
    rows = sorted({cy for _, cy in out.tables.values()})
    if len(rows) != 3:
        return
    ty = mm(c['furniture']['table']['size'][1])
    lo, mid, hi = rows
    aisles = {'lo': ((lo + ty / 2) + (mid - ty / 2)) / 2, 'hi': ((mid + ty / 2) + (hi - ty / 2)) / 2}
    fw = out.field[0]
    pad = mm(c['loop']['costmap_padding'])
    half_w = mm(c['robot']['body']['width']) / 2
    mid_east = max(cx for cx, cy in out.tables.values() if cy == mid) + table_x / 2 + chair_out
    r = turn_diameter(c) / 2
    fh = out.field[1]
    fp = footprint(c)
    front, rear = max(p[0] for p in fp), -min(p[0] for p in fp)
    hw = max(abs(p[1]) for p in fp)
    # give-way pocket where the middle row's east table would be (T6): the robot drives in forwards
    # from the lower aisle facing up, footprint centred on the middle row, and backs out down to it
    obstacles = [(b.center[0] - b.size[0] / 2, b.center[1] - b.size[1] / 2,
                  b.center[0] + b.size[0] / 2, b.center[1] + b.size[1] / 2)
                 for b in out.boxes if b.collide and not b.name.startswith('wall_')]
    if c['loop'].get('yield_middle'):
        px = mid_east + pad + hw + 0.005
        mirror = c['loop'].get('yield_mirror')
        if mirror:   # by the wall (outer U-turn lane): as far east as the tray's swing on the half circle allows
            R = mm(c['loop'].get('uturn_radius', 200))
            px = out.field[0] - pad - 0.025 - math.hypot(R + hw, rear) + R
        py = mid + (rear - front) / 2
        rect = (px - hw, py - rear, px + hw, py + front)
        name = 'yield_mid'
        label = c['loop']['yield_middle'] if isinstance(c['loop']['yield_middle'], str) else '가운데 양보 자리'
        # from the lower aisle: drive in facing up, back out down to it
        out.poses[name] = (px, py, math.pi / 2)
        out.yield_spots[name] = {'table': label, 'entry': [round(px, 3), round(aisles['lo'], 3)],
                                 'back': round(py - aisles['lo'], 3), 'margin': round(rect[0] - mid_east - pad, 3),
                                 'rect': [round(v, 3) for v in rect]}
        if mirror:   # by the wall it can be entered from either aisle: from the upper one facing down
            qy = mid - (rear - front) / 2
            out.poses[name + '_hi'] = (px, qy, -math.pi / 2)
            out.yield_spots[name + '_hi'] = {'table': label, 'entry': [round(px, 3), round(aisles['hi'], 3)],
                                             'back': round(aisles['hi'] - qy, 3), 'margin': round(rect[0] - mid_east - pad, 3),
                                             'rect': [round(v, 3) for v in rect]}
        out.boxes.append(Box(f'zone_{name}', (px, (rect[1] + rect[3]) / 2, 0.0003), (2 * hw, rect[3] - rect[1], 0.0006),
                             (0.55, 0.55, 0.55), collide=False, alpha=0.35))
        obstacles.append(rect)
        if not mirror:
            mid_east = rect[2]

    def clearance(x, y):
        """distance from a turning centre to the nearest obstacle / wall, minus turn radius + padding"""
        d = min(x, fw - x, y, fh - y)
        for x0, y0, x1, y1 in obstacles:
            d = min(d, math.hypot(max(x0 - x, 0, x - x1), max(y0 - y, 0, y - y1)))
        return d - r - pad

    # loop corners: one x for both, each y between its aisle and the middle row, chosen for the most
    # room to turn (chairs of the top/bottom rows, the middle row and the pocket, the wall)
    best = None
    steps = lambda a, b: [a + (b - a) * k / 40 for k in range(41)]
    for x in steps(mid_east + hw, fw - hw):
        ylo = max(steps(aisles['lo'], mid), key=lambda y: clearance(x, y))
        yhi = max(steps(mid, aisles['hi']), key=lambda y: clearance(x, y))
        m = min(clearance(x, ylo), clearance(x, yhi))
        if best is None or m > best[0]:
            best = (m, x, ylo, yhi)
    out.loop_margin, x, ylo, yhi = best                                  # m (negative = cannot turn)
    # west end of the exit: east of the pickup zones, so turning there (turn circle + padding) never
    # sweeps a robot parked in a pickup zone; it then backs into a free pickup zone.
    wait_east = max((mm(z['rect'][2]) for n, z in c.get('zones', {}).items() if n.startswith('pickup')),
                    default=0.0)
    west = max(r + pad + 0.06, wait_east + r + pad)
    out.west_margin = min(clearance(west, aisles['lo']), clearance(west, aisles['hi']))
    out.poses['loop_east_lo'] = (x, ylo, math.pi / 2)        # face up: heading for the upper aisle
    out.poses['loop_east_hi'] = (x, yhi, -math.pi / 2)       # face down
    out.poses['loop_west_lo'] = (west, aisles['lo'], math.pi)
    out.poses['loop_west_hi'] = (west, aisles['hi'], math.pi)
    for stop, name in out.serves.items():
        tx = out.tables[name][0]
        sx, sy, _ = out.poses[stop]
        lower = sy < mid
        loop = (['loop_east_lo', 'loop_corner_hi', 'loop_west_hi'] if lower
                else ['loop_east_hi', 'loop_corner_lo', 'loop_west_lo'])
        # first straight ahead until the tray has passed the table's chairs: turning on the spot at the
        # serving stop (tray 60 mm from the table) swings the tray into the table
        cx = min(tx + table_x / 2 + chair_out + rear + pad, x)
        if cx > sx + 0.05:
            out.poses[f'clear_{stop[6:]}'] = (cx, sy, 0.0)
            loop = [f'clear_{stop[6:]}'] + loop

        out.routes[stop] = loop
    # arriving at the other aisle's corner from the passage: face west
    out.poses['loop_corner_lo'] = (x, ylo, math.pi)
    out.poses['loop_corner_hi'] = (x, yhi, math.pi)
    # one-robot sections: the two aisles from the west chairs to the east wall, and the east passage
    west_face = min(cx for cx, _ in out.tables.values()) - table_x / 2 - chair_out
    edges = {'lo': (lo + ty / 2, mid - ty / 2), 'hi': (mid + ty / 2, hi - ty / 2)}
    for k, (y0, y1) in edges.items():
        out.lanes[f'aisle_{k}'] = [round(v, 3) for v in (west_face, y0, fw, y1)]
    out.lanes['passage'] = [round(v, 3) for v in (mid_east, aisles['lo'], fw, aisles['hi'])]
    if c['loop'].get('yield_mirror'):
        uturn_exits(out, c, x, aisles, mid)


def uturn_exits(out, c, x_inner, aisles, mid):
    """Smooth U-turns round the middle row's east end (pocket by the wall, entered from either aisle).

    The aisles (~313 mm) are too narrow to spin in with the tray (turning circle ~430 mm), so the robot
    turns on a half circle of radius R centred on the middle row: the tray's outer corner swings out only
    ~65 mm and stays clear of the top/bottom tables. Two lanes:
      inner: centre (x_inner - R, mid), straight part at x_inner (between the middle row and the pocket)
      outer: centre (pocket_x - R, mid), straight part at pocket_x by the wall = the give-way pocket. A robot
             that gives way drives the outer lane to its middle, waits, then drives on (no reversing).
    Entering from the top aisle leaves by the bottom one and vice versa. Paths are [x, y, yaw] every ~2 cm,
    followed with Nav2 FollowPath (controller UTurn: short look-ahead, no spinning).
    A serving stop too far east to lead into the half circle backs straight up first (BackUp).
    """
    R = mm(c['loop'].get('uturn_radius', 200))
    lead = mm(c['loop'].get('uturn_lead', 200))       # length of the slant from the serving line onto the circle
    fp = footprint(c)
    front, rear = max(p[0] for p in fp), -min(p[0] for p in fp)
    hw = max(abs(p[1]) for p in fp)
    pad = mm(c['loop']['costmap_padding'])
    # outer lane: the tray's outer corner (radius sqrt((R + hw)^2 + rear^2) from the centre) keeps padding + 25 mm off the wall
    swing = math.hypot(R + hw, rear)
    px = min(out.poses['yield_mid'][0], out.field[0] - pad - 0.025 - swing + R)
    lanes = {'inner': x_inner - R, 'outer': px - R}
    step = 0.02

    def line(a, b):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        return [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, yaw) for k in range(n + 1)]

    def arc(cx, cy, a0, a1, cw):
        n = max(2, int(abs(a1 - a0) * R / step))
        pts = []
        for k in range(n + 1):
            a = a0 + (a1 - a0) * k / n
            pts.append((cx + R * math.cos(a), cy + R * math.sin(a), a - math.pi / 2 if cw else a + math.pi / 2))
        return pts

    def join(*parts):
        out_pts = []
        for p in parts:
            for q in p:
                if not out_pts or math.hypot(q[0] - out_pts[-1][0], q[1] - out_pts[-1][1]) > 1e-4:
                    out_pts.append(q)
        return [[round(v, 3) for v in q] for q in out_pts]

    # where the yielder waits on the outer lane: past the east point by wait_a, so that its body + tray
    # (front ahead, rear behind the wheels) is centred on the middle line, not reaching for the aisle it
    # came from (at the east point the tray reached the aisle line)
    wait_a = math.asin(min(1.0, (rear - front) / 2 / R))
    for stop in out.serves:
        sx, sy, _ = out.poses[stop]
        down = sy > mid                               # top aisle: turn down (clockwise), leave by the bottom
        y_in, y_out = mid + R if down else mid - R, mid - R if down else mid + R
        exit_pose = 'loop_west_lo' if down else 'loop_west_hi'
        e = {'then': [exit_pose], 'pocket': 'yield_mid_hi' if down else 'yield_mid',
             'arc_x': {k: round(v, 3) for k, v in lanes.items()}, 'line_y': round(sy, 3)}
        for lane, x0 in lanes.items():
            start = x0 - lead
            b = max(0.0, sx - start)                      # past the lead start: back up to it (a steep slant swings the tray)
            s0 = (start, sy) if b else (sx, sy)
            a0, a1 = (math.pi / 2, -math.pi / 2) if down else (-math.pi / 2, math.pi / 2)
            circle = arc(x0, mid, a0, a1, cw=down)
            tail = line((x0, y_out, math.pi), (lanes['inner'] - 0.05, y_out, math.pi))
            path = join(line(s0, (x0, y_in)), circle, tail)
            if lane == 'inner':
                e['back'] = round(b, 3)
                e['inner'] = path
            else:
                e['back_outer'] = round(b, 3)
                at = -wait_a if down else wait_a            # the pocket: a little past the lane's east point
                e['outer_a'] = join(line(s0, (x0, y_in)), arc(x0, mid, a0, at, cw=down))
                e['outer_b'] = join(arc(x0, mid, at, a1, cw=down), tail)
        out.exits[stop] = e
    # the pocket on the outer lane, facing about down (entered from the top aisle) or up (from the bottom)
    pxo = lanes['outer'] + R
    for name, a, aisle in (('yield_mid_hi', -wait_a, 'hi'), ('yield_mid', wait_a, 'lo')):
        x, y = lanes['outer'] + R * math.cos(a), mid + R * math.sin(a)
        yaw = a - math.pi / 2 if a < 0 else a + math.pi / 2
        out.poses[name] = (round(x, 3), round(y, 3), round(yaw, 3))
        c, sn = math.cos(yaw), math.sin(yaw)
        xs = [x + c * fx - sn * fy for fx, fy in fp]
        ys = [y + sn * fx + c * fy for fx, fy in fp]
        out.yield_spots[name] = {'table': out.yield_spots[name]['table'],
                                 'entry': [round(lanes['outer'] - lead, 3), round(aisles[aisle], 3)],
                                 'back': 0.0, 'margin': 0.0,
                                 'rect': [round(v, 3) for v in (min(xs), min(ys), max(xs), max(ys))]}
    out.routes = {}
    for b in out.boxes:                                   # floor mark: where a robot waits in the pocket
        if b.name == 'zone_yield_mid':
            b.center = (pxo, mid, b.center[2])
            b.size = (2 * hw, front + rear + (rear - front), b.size[2])


def tray_box(raw):
    """Tray centre x (base_footprint frame) and size, metres."""
    b, tr = raw['robot']['body'], raw['robot']['tray']
    length, width = mm(tr['length']), mm(tr['width'])
    x = mm(b['rear']) - mm(tr['gap']) - length / 2
    return {'x': x, 'length': length, 'width': width, 'height': mm(tr['height']), 'rim': mm(tr['rim'])}


def footprint(raw):
    """Nav2 footprint polygon (body + tray), metres, base_footprint frame."""
    b = raw['robot']['body']
    t = tray_box(raw)
    front, rear, hw = mm(b['front']), mm(b['rear']), mm(b['width']) / 2
    tf, tr, tw = t['x'] + t['length'] / 2, t['x'] - t['length'] / 2, t['width'] / 2
    pts = [[front, hw], [front, -hw], [rear, -hw], [tf, -tw], [tr, -tw], [tr, tw], [tf, tw], [rear, hw]]
    return [[round(x, 3), round(y, 3)] for x, y in pts]


def turn_diameter(raw):
    return 2 * max(math.hypot(x, y) for x, y in footprint(raw))
