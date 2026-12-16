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
    routes: dict = field(default_factory=dict)   # serve pose -> poses to go through after serving (none now)
    lanes: dict = field(default_factory=dict)    # one-robot sections [x0, y0, x1, y1] (the aisle)
    gates: dict = field(default_factory=dict)    # gate_N -> waiting spot at the aisle entrance (traffic)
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

    r = c['robot']
    tb = tray_box(c)
    tray_off, tray_x, tray_y = tb['x'], tb['length'], tb['width']
    centres = {name: tuple(map(mm, t['center'])) for name, t in c['tables'].items()}

    for name, t in c['tables'].items():
        cx, cy = centres[name]
        out.tables[name] = (cx, cy)
        b.append(Box(f'{name}_table', (cx, cy, tz / 2), (tx, ty, tz), CARDBOARD))
        # serving stop: robot on the aisle's centre line facing -x (west, the way out), tray (behind the body,
        # so east of it) centred on the table. It drives in eastwards, turns round on the centre line, serves
        # and leaves forwards. The centre line is midway between this table's serving face and whatever faces
        # it (other row / wall).
        s = 1 if t['serve_side'] == 'up' else -1
        face = cy + s * ty / 2
        opposite = [oy - s * ty / 2 for ox, oy in centres.values() if s * (oy - cy) > 1e-6 and abs(ox - cx) < tx]
        far = (min(opposite) if s > 0 else max(opposite)) if opposite else (fh if s > 0 else 0.0)
        y = (face + far) / 2
        x = cx + tray_off                     # tray_off < 0: tray centre behind the base
        out.poses[f'serve_{name}'] = (x, y, math.pi)
        b.append(Box(f'{name}_serve_mark', (cx, face + s * 0.02, 0.001), (tray_x, 0.03, 0.002), PINK,
                     collide=False, alpha=0.8))

    z = c['zones']
    for name in z:
        x0, y0, x1, y1 = map(mm, z[name]['rect'])
        b.append(Box(f'zone_{name}', ((x0 + x1) / 2, (y0 + y1) / 2, 0.0005), (x1 - x0, y1 - y0, 0.001),
                     tuple(z[name]['color']), collide=False, alpha=0.6))
    aisle_traffic(out, c, tx, ty)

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


def aisle_traffic(out, c, tx, ty):
    """The one aisle between the two rows (one robot at a time) and a waiting spot at its entrance per robot.

    lane: from the west faces of the tables to the east wall, between the rows. gate_N (yaml `gates`):
    just west of the tables, facing +x, beside the aisle's centre line (south or north) so that a robot
    leaving along the centre line passes it with both footprints padded and 30 mm between.
    """
    rows = sorted({cy for _, cy in out.tables.values()})
    if len(rows) != 2:
        return
    fw = out.field[0]
    pad = mm(c['loop']['costmap_padding'])
    fp = footprint(c)
    front, rear = max(p[0] for p in fp), -min(p[0] for p in fp)
    hw = max(abs(p[1]) for p in fp)
    west = min(cx for cx, _ in out.tables.values()) - tx / 2
    y0, y1 = rows[0] + ty / 2, rows[1] - ty / 2
    ay = (y0 + y1) / 2
    out.lanes['aisle'] = [round(v, 3) for v in (west, y0, fw, y1)]
    out.poses['aisle_mouth'] = (west - 0.10, ay, math.pi)          # leaving: just outside the aisle, facing west
    gx = west - front - pad - 0.02
    side = {'south': -1, 'north': 1}
    for name, g in (c.get('gates') or {}).items():
        gy = ay + side[g['side']] * (2 * (hw + pad) + 0.03)
        out.poses[name] = (gx, gy, 0.0)
        out.gates[name] = {'rect': [round(v, 3) for v in (gx - rear, gy - hw, gx + front, gy + hw)]}
        out.boxes.append(Box(f'zone_{name}', (gx + (front - rear) / 2, gy, 0.0003), (front + rear, 2 * hw, 0.0006),
                             (0.55, 0.55, 0.55), collide=False, alpha=0.35))
    r = turn_diameter(c) / 2
    out.raw.setdefault('_checks', {})['aisle_turn_margin_mm'] = round(((y1 - y0) / 2 - r - pad) * 1000)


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
