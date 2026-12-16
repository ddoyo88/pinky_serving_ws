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


@dataclass
class Layout:
    field: tuple
    boxes: list = field(default_factory=list)
    poses: dict = field(default_factory=dict)    # name -> (x, y, yaw) of base_footprint, m / rad
    tables: dict = field(default_factory=dict)   # name -> (x, y) table centre, m
    routes: dict = field(default_factory=dict)   # serve pose -> loop poses to leave by the other aisle
    loop_margin: float = 0.0                     # corner clearance (wall and chairs), m
    yield_spots: dict = field(default_factory=dict)  # name -> pocket by an east-row table (traffic: give way there)
    lanes: dict = field(default_factory=dict)        # one-robot sections (aisles, east passage): [x0, y0, x1, y1]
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
    sx, sy, sz = map(mm, f['chair_seat']['size'])
    bt, bh = mm(f['chair_back']['thickness']), mm(f['chair_back']['height'])
    gap = mm(f['chair_gap'])

    r = c['robot']
    tb = tray_box(c)
    tray_off, tray_x, tray_y = tb['x'], tb['length'], tb['width']
    serve_gap = mm(r['serve_gap'])

    for name, t in c['tables'].items():
        cx, cy = map(mm, t['center'])
        out.tables[name] = (cx, cy)
        b.append(Box(f'{name}_table', (cx, cy, tz / 2), (tx, ty, tz), CARDBOARD))
        for side, d in (('L', -1), ('R', 1)):
            seat_x = cx + d * (tx / 2 + gap + sx / 2)
            b.append(Box(f'{name}_chair{side}_seat', (seat_x, cy, sz / 2), (sx, sy, sz), CHAIR))
            back_x = cx + d * (tx / 2 + gap + sx - bt / 2)        # outer face of the seat
            b.append(Box(f'{name}_chair{side}_back', (back_x, cy, bh / 2), (bt, sy, bh), BACKREST))
        # serving stop: robot drives along x (yaw 0), tray (behind the body) centred on the table,
        # tray side edge serve_gap from the table face
        s = 1 if t['serve_side'] == 'up' else -1
        y = cy + s * (ty / 2 + serve_gap + tray_y / 2)
        x = cx - tray_off
        out.poses[f'serve_{name}'] = (x, y, 0.0)
        b.append(Box(f'{name}_serve_mark', (cx, y, 0.001), (tray_x, tray_y, 0.002), PINK, collide=False, alpha=0.8))

    z = c['zones']
    for name in z:
        x0, y0, x1, y1 = map(mm, z[name]['rect'])
        b.append(Box(f'zone_{name}', ((x0 + x1) / 2, (y0 + y1) / 2, 0.0005), (x1 - x0, y1 - y0, 0.001),
                     tuple(z[name]['color']), collide=False, alpha=0.6))
    loop_routes(out, c, tx, gap + sx)

    # waiting: footprint centred in the zone; pickup: tray rear wall_gap from the west wall
    foot_back = -tray_off + tray_x / 2            # base -> tray rear edge
    foot_len = foot_back + mm(r['body']['front'])
    for name in sorted(n for n in z if n.startswith('waiting')):     # one parking spot per robot
        wx0, wy0, wx1, wy1 = map(mm, z[name]['rect'])
        out.poses[name] = ((wx0 + wx1) / 2 + foot_back - foot_len / 2, (wy0 + wy1) / 2, 0.0)
    px0, py0, px1, py1 = map(mm, z['pickup']['rect'])
    out.poses['pickup'] = (px0 + mm(r['wall_gap']) + foot_back, (py0 + py1) / 2, 0.0)

    a = c['doosan_arm']
    ax, ay, ar = mm(a['base'][0]), mm(a['base'][1]), mm(a['radius'])
    grey = (0.80, 0.82, 0.85)
    b += [Box('doosan_base', (ax, ay, 0.06), (2 * ar, 2 * ar, 0.12), grey, collide=False, kind='cylinder'),
          Box('doosan_link1', (ax, ay, 0.30), (0.09, 0.09, 0.36), grey, collide=False, kind='cylinder'),
          Box('doosan_link2', (ax + 0.12, ay, 0.48), (0.30, 0.07, 0.07), grey, collide=False),
          Box('doosan_gripper', (ax + 0.27, ay, 0.42), (0.04, 0.06, 0.12), (0.2, 0.3, 0.6), collide=False)]
    return out


def loop_routes(out, c, table_x, chair_out):
    """Corner points of the loop and the exit route for every serving stop.

    Rows = tables with the same y; the two aisles lie between consecutive rows. The middle row's
    east end (outer chair face) to the east wall is the vertical passage joining them. The corner x
    is midway between "room to spin next to the wall" and "room to pass the middle-row chairs".
    Exit = [straight ahead past the table's chairs, corner of this aisle, corner of the other aisle,
    west end of the other aisle].
    The west end stays east of the waiting zones (its turn circle does not reach them).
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
    x_min, x_max = mid_east + half_w + pad, fw - r - pad
    x = (x_min + x_max) / 2
    out.loop_margin = (x_max - x_min) / 2                               # same on both sides, m
    # west end of the exit: east of the waiting zones, so turning there (turn circle + padding) never
    # sweeps a robot parked in its waiting zone; it then drives to pickup / its waiting zone.
    wait_east = max((mm(z['rect'][2]) for n, z in c.get('zones', {}).items() if n.startswith('waiting')),
                    default=0.0)
    west = max(r + pad + 0.06, wait_east + r + pad)
    out.poses['loop_east_lo'] = (x, aisles['lo'], math.pi / 2)        # face up: heading for the upper aisle
    out.poses['loop_east_hi'] = (x, aisles['hi'], -math.pi / 2)       # face down
    out.poses['loop_west_lo'] = (west, aisles['lo'], math.pi)
    out.poses['loop_west_hi'] = (west, aisles['hi'], math.pi)
    fp = footprint(c)
    rear = -min(p[0] for p in fp)
    for name, (tx, _) in out.tables.items():
        sx, sy, _ = out.poses[f'serve_{name}']
        lower = sy < mid
        loop = (['loop_east_lo', 'loop_corner_hi', 'loop_west_hi'] if lower
                else ['loop_east_hi', 'loop_corner_lo', 'loop_west_lo'])
        # first straight ahead until the tray has passed the table's chairs: turning on the spot at the
        # serving stop (tray 60 mm from the table) swings the tray into the table
        cx = min(tx + table_x / 2 + chair_out + rear + pad, x)
        if cx > sx + 0.05:
            out.poses[f'clear_{name}'] = (cx, sy, 0.0)
            loop = [f'clear_{name}'] + loop
        out.routes[f'serve_{name}'] = loop
    # arriving at the other aisle's corner from the passage: face west
    out.poses['loop_corner_lo'] = (x, aisles['lo'], math.pi)
    out.poses['loop_corner_hi'] = (x, aisles['hi'], math.pi)
    yield_pockets(out, c, x, aisles, rows, r, pad)
    # one-robot sections: the two aisles from the west chairs to the east wall, and the east passage
    west_face = min(cx for cx, _ in out.tables.values()) - table_x / 2 - chair_out
    edges = {'lo': (lo + ty / 2, mid - ty / 2), 'hi': (mid + ty / 2, hi - ty / 2)}
    for k, (y0, y1) in edges.items():
        out.lanes[f'aisle_{k}'] = [round(v, 3) for v in (west_face, y0, fw, y1)]
    out.lanes['passage'] = [round(v, 3) for v in (mid_east, aisles['lo'], fw, aisles['hi'])]


def yield_pockets(out, c, x, aisles, rows, r, pad):
    """Corner pockets east of the top/bottom-row east tables (T2, T4): one robot gives way there.

    The pocket is straight on from the loop corner along the east passage (corner x), between the
    corner's turning circle and the wall: the robot drives in forwards (facing the wall), and backs
    out to the corner. Its pose y is midway between "tray clear of the corner's turning circle"
    and "front clear of the wall" (both with the costmap padding).
    """
    fp = footprint(c)
    front, rear = max(p[0] for p in fp), -min(p[0] for p in fp)
    fh = out.field[1]
    if c['loop'].get('yield_x') is not None:      # pocket x set by hand (east of the corner, nearer the wall)
        x = mm(c['loop']['yield_x'])
    for k, row, sign in (('hi', rows[2], 1), ('lo', rows[0], -1)):
        table = max((n for n, (tx, ty) in out.tables.items() if ty == row), key=lambda n: out.tables[n][0])
        ay = aisles[k]
        near = ay + sign * (r + pad + rear)                  # tray just outside the corner's turning circle
        far = (fh - pad - front) if sign > 0 else (pad + front)
        y = (near + far) / 2
        if (y - far) * sign > 0:                   # not enough room: keep the pocket inside the walls
            y = far
        name = f'yield_{table}'
        out.poses[name] = (x, y, sign * math.pi / 2)
        y0, y1 = (y - rear, y + front) if sign > 0 else (y - front, y + rear)     # footprint, along y
        hw = max(abs(p[1]) for p in fp)
        out.yield_spots[name] = {'table': table, 'entry': [round(x, 3), round(ay, 3)],
                                 'back': round(abs(y - ay), 3), 'margin': round(abs(far - near) / 2, 3),
                                 'rect': [round(v, 3) for v in (x - hw, y0, x + hw, y1)]}
        out.boxes.append(Box(f'zone_{name}', (x, (y0 + y1) / 2, 0.0003), (2 * hw, y1 - y0, 0.0006),
                             (0.55, 0.55, 0.55), collide=False, alpha=0.35))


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
