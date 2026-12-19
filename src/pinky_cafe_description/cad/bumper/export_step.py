#!/usr/bin/env python3
"""
Build the bumper as an exact B-rep solid (OpenCascade via CadQuery) and write STEP.

    python3 export_step.py bumper_v1.yaml [--out bumper_v1.step]

The STL from generate_bumper.py is a triangle mesh; converting it would give thousands of
triangular faces. Here the same parameters (and the same construction as
the soccer project's generate_bumper.build_spec) are rebuilt with exact geometry instead:

  * flat regions are single planar faces,
  * rounds are true circular arcs (cylindrical faces), the ultrasonic holes are a true
    cylinder + cone,
  * every fillet is built from its corner so the arc is tangent (G1) to both faces it
    joins; the two step fillets meet each other tangentially (S curve); the hook arm's
    flat faces run tangentially into the hook arc (the mesh version overlaps the arm
    0.2 mm past that point, a kink of < 0.01 mm that is left out here).
  * corners that are sharp in the design stay sharp: where the outer S arc and the step
    inner round are cut by the step back face (x = step_x), and the 90 deg edges to the
    top/bottom faces.

Output frame: base_link, millimetres (the same frame as the YAML), so the part drops
straight into the robot assembly.

Needs: cadquery (pip install cadquery), pyyaml, numpy.
"""
import argparse
import math
from pathlib import Path

import cadquery as cq
import yaml

HERE = Path(__file__).resolve().parent


def prism(wp_pts, z, arcs=()):
    """Extrude a closed 2D outline over z.

    wp_pts: list of items, each either ('L', (x, y)) for a line to the point or
    ('A', (xm, ym), (x, y)) for a circular arc through the mid point to the end point.
    The first item must be ('L', start).
    """
    z0, z1 = sorted(z)
    wp = cq.Workplane('XY', origin=(0, 0, z0))
    first = wp_pts[0][1]
    wp = wp.moveTo(*first)
    for item in wp_pts[1:]:
        if item[0] == 'L':
            wp = wp.lineTo(*item[1])
        else:
            wp = wp.threePointArc(item[1], item[2])
    return wp.close().extrude(z1 - z0)


def box(x, y, z):
    (x0, x1), (y0, y1), (z0, z1) = sorted(x), sorted(y), sorted(z)
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False) \
        .translate((x0, y0, z0))


def corner_piece(corner, a, b, r, z, e=0.05):
    """Region between a 90 deg corner and its tangent fillet arc (exact arc).

    Same definition as generate_bumper.corner_piece: subtract it to round a convex corner,
    add it to fill a concave one. The arc is tangent to both faces by construction
    (centre = corner + r (a + b)).
    """
    px, py = corner
    cx, cy = px + r * (a[0] + b[0]), py + r * (a[1] + b[1])
    k = 1 / math.sqrt(2)
    mid = (cx - r * k * (a[0] + b[0]), cy - r * k * (a[1] + b[1]))
    p_a = (px + r * a[0], py + r * a[1])
    p_b = (px + r * b[0], py + r * b[1])
    return prism([('L', (px - e * (a[0] + b[0]), py - e * (a[1] + b[1]))),
                  ('L', (p_a[0] - e * b[0], p_a[1] - e * b[1])),
                  ('L', p_a), ('A', mid, p_b),
                  ('L', (p_b[0] - e * a[0], p_b[1] - e * a[1]))], z)


def build(p):
    fp, sw, h, us = p['front_plate'], p['side_walls'], p['hooks'], p['ultrasonic_holes']
    fil = p.get('fillets', {})
    if fp.get('edge_chamfer', 0.0):
        raise SystemExit('edge_chamfer > 0 is not supported by the STEP export')
    front_x = fp['back_x'] + fp['thickness']
    W = fp['half_width']
    r_in = h['standoff_radius'] + h['radial_clearance']
    r_out = r_in + h['hook_thickness']
    hz = (h['plate_gap_bottom_z'] + h['height_clearance'] / 2,
          h['plate_gap_top_z'] - h['height_clearance'] / 2)
    full_z = (fp['bottom_z'], fp['top_z'])
    cut_z = (full_z[0] - 1, full_z[1] + 1)
    cr = fp.get('corner_radius', 0.0)
    notes = []

    body = box((fp['back_x'], front_x), (-W, W), full_z)
    cuts = []
    for s in (1, -1):
        def m(pt):                                    # mirror a point for the right side
            return (pt[0], s * pt[1])

        def my(y0, y1):                               # mirror a y range
            return (s * y0, s * y1)

        def piece(corner, a, b, r, z):
            return corner_piece(m(corner), m(a), m(b), r, z)

        cy = s * h['standoff_y']
        y_arm_out = h['standoff_y'] - r_in
        y_arm_in = y_arm_out - h['arm_thickness']
        y_wall_in = W - sw['thickness']
        step_x1 = sw['step_x'] + sw['step_length']

        r_si, r_sw = fil.get('step_inner', 0.0), fil.get('step_wall', 0.0)
        face = y_wall_in - y_arm_in
        if r_si + r_sw > face:
            k = face / (r_si + r_sw)
            r_si, r_sw = r_si * k, r_sw * k
            if s > 0:
                notes.append(f'step fillets scaled to {r_si:.3f} / {r_sw:.3f} mm '
                             f'(tangent S on the {face:.2f} mm step face)')

        # side wall, step, arm (generate_bumper: same boxes; the wall ends at the front
        # plate, the front corner round is cut below)
        body = body.union(box((sw['step_x'], front_x), my(W, y_wall_in), full_z))
        body = body.union(box((sw['step_x'], step_x1), my(W, y_arm_in), full_z))
        # the arm ends exactly at the standoff axis (x = standoff_x), where its two flat
        # faces are tangent to the hook arc. generate_bumper overlaps it 0.2 mm further
        # back for the mesh boolean, which leaves a 0.2 mm kink; the B-rep does not need it.
        body = body.union(box((h['standoff_x'], step_x1), my(y_arm_out, y_arm_in), hz))

        # hook arc behind the standoff + full round tip (a true cylinder, tangent to both
        # arc faces because its diameter equals the hook thickness)
        r_mid, r_cap = (r_in + r_out) / 2, (r_out - r_in) / 2
        wrap = math.radians(h['wrap_deg']) - r_cap / r_mid
        a0, a1 = -math.pi / 2 - wrap, -math.pi / 2
        am = (a0 + a1) / 2
        cx0 = h['standoff_x']

        def pol(r, a):
            return (cx0 + r * math.cos(a), h['standoff_y'] + r * math.sin(a))

        hook = prism([('L', pol(r_in, a0)), ('A', pol(r_in, am), pol(r_in, a1)),
                      ('L', pol(r_out, a1)), ('A', pol(r_out, am), pol(r_out, a0))], hz)
        tip_c = pol(r_mid, a0)
        tip = cq.Workplane('XY', origin=(0, 0, hz[0])).center(*tip_c).circle(r_cap) \
            .extrude(hz[1] - hz[0])
        if s < 0:
            hook = hook.mirror('XZ')
            tip = tip.mirror('XZ')
        body = body.union(hook).union(tip)

        # concave fillets (fills)
        if fil.get('wall_root'):
            body = body.union(piece((fp['back_x'], y_wall_in), (-1, 0), (0, -1),
                                    fil['wall_root'], full_z))
        if r_sw:
            body = body.union(piece((step_x1, y_wall_in), (0, -1), (1, 0), r_sw, full_z))

        # fill in front of the standoff: standoff circle (r_in) then a convex arc rf,
        # tangent to the circle and to the outer face y = W (S curve)
        rf = h['front_wrap_fillet']
        dy = W - rf - h['standoff_y']
        dx = math.sqrt((r_in + rf) ** 2 - dy ** 2)
        c2 = (cx0 + dx, h['standoff_y'] + dy)
        t = math.atan2(dy, dx)
        y_low = h['standoff_y'] - r_in - h['arm_thickness'] / 2
        x_in = c2[0] + 0.05
        ring1_mid = pol(r_in, (-math.pi / 2 + t) / 2)
        tp = pol(r_in, t)
        ring2_mid_a = (t + math.pi + math.pi / 2) / 2
        ring2_mid = (c2[0] + rf * math.cos(ring2_mid_a), c2[1] + rf * math.sin(ring2_mid_a))
        ring2_end = (c2[0] + rf * math.cos(math.pi / 2), c2[1] + rf * math.sin(math.pi / 2))
        pts = [('L', (cx0, y_low)), ('L', pol(r_in, -math.pi / 2)),
               ('A', ring1_mid, tp), ('A', ring2_mid, ring2_end),
               ('L', (x_in, W)), ('L', (x_in, y_low))]
        fill = prism(pts, hz)
        if s < 0:
            fill = fill.mirror('XZ')
        body = body.union(fill)

        # convex rounds (cuts, after all adds as in generate_bumper)
        cuts.append(piece((c2[0] - rf, W), (1, 0), (0, -1), rf, cut_z))
        if cr > 0:
            cuts.append(piece((front_x, W), (0, -1), (-1, 0), cr, cut_z))
        if r_si:
            cuts.append(piece((step_x1, y_arm_in), (-1, 0), (0, 1), r_si, cut_z))
    for c in cuts:
        body = body.cut(c)

    # ultrasonic holes: cylinder (can + clearance) then a cone opening to the front
    r0 = us['can_radius'] + us['clearance']
    x_end = front_x + 1.0
    r1 = r0 + (x_end - us['can_front_x']) * math.tan(math.radians(us['cone_half_angle_deg']))
    yz = cq.Plane(origin=(0, 0, 0), xDir=(0, 1, 0), normal=(1, 0, 0))
    for yc in us['centers_y']:
        x0 = fp['back_x'] - 1.0
        cyl = cq.Solid.makeCylinder(r0, us['can_front_x'] - x0,
                                    cq.Vector(x0, yc, us['center_z']), cq.Vector(1, 0, 0))
        cone = cq.Solid.makeCone(r0, r1, x_end - us['can_front_x'],
                                 cq.Vector(us['can_front_x'], yc, us['center_z']),
                                 cq.Vector(1, 0, 0))
        body = body.cut(cq.Workplane(yz).add(cyl)).cut(cq.Workplane(yz).add(cone))

    # merge faces that lie on the same plane / cylinder (UnifySameDomain)
    solid = body.clean().val()
    return solid, notes


def summary(solid):
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.GeomAbs import GeomAbs_SurfaceType as T
    names = {T.GeomAbs_Plane: 'plane', T.GeomAbs_Cylinder: 'cylinder',
             T.GeomAbs_Cone: 'cone', T.GeomAbs_Sphere: 'sphere'}
    count = {}
    for f in solid.Faces():
        k = names.get(BRepAdaptor_Surface(f.wrapped).GetType(), 'other')
        count[k] = count.get(k, 0) + 1
    return count


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('params', type=Path)
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    p = yaml.safe_load(args.params.read_text())
    out = args.out or HERE / f"{p['name']}.step"
    solid, notes = build(p)
    if not solid.isValid():
        raise SystemExit('the B-rep solid is not valid')
    out.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(cq.Workplane().add(solid), str(out), cq.exporters.ExportTypes.STEP)
    bb = solid.BoundingBox()
    print(p['name'], *notes, sep='\n')
    print(f'solids {len(solid.Solids())}, faces {len(solid.Faces())} {summary(solid)}')
    print(f'volume {solid.Volume() / 1000:.3f} cm^3')
    print(f'bounds mm x[{bb.xmin:.2f},{bb.xmax:.2f}] y[{bb.ymin:.2f},{bb.ymax:.2f}] '
          f'z[{bb.zmin:.2f},{bb.zmax:.2f}]')
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
