#!/usr/bin/env python3
"""
Build cup holder v1 as an exact B-rep (CadQuery) and write every derived file.

    python3 build_cup_holder.py [cup_holder_v1.yaml]

Writes (paths relative to the package):
  cad/cup_holder/<name>.step                 holder, base_link frame, mm
  cad/cup_holder/<name>_print.stl            holder moved so the bed is z = 0 (upright)
  meshes/accessories/cup_holder/<name>.stl   holder for the URDF (base_link frame, mm)
  meshes/accessories/cup_holder/ball_caster.stl     from cad/reference/ball_caster.step
  meshes/accessories/cup_holder/pet_cup.stl  from cad/reference/PET_Cup_V26.step (revolved, visual)
  config/accessories/<name>.yaml             mass, inertia, caster and cup poses for the URDF

Geometry (details and measured references in the YAML):
  * a box with rounded vertical edges; its robot face rests on the plate rear edges,
  * a conical pocket with the cup's own taper + a constant radial clearance, so the cup
    bottom sits on the floor and the wall gap is the same over the whole depth,
  * bumper v1 snap hooks on the rear standoffs; each arm is a 16 mm cantilever freed by a
    slot in the holder face (45 deg gable roof, prints without support),
  * four ball casters in a symmetric 2 x 2 grid. Each flange sits in a locating recess cut
    from the caster's own outline (+ offset), so the mounting face is exactly one caster
    height above the ground; a shallow circle in the recess takes double-sided tape.

Needs: cadquery, pyyaml.
"""
import argparse
import math
from pathlib import Path

import cadquery as cq
import yaml

HERE = Path(__file__).resolve().parent
PKG = HERE.parent.parent
REF = PKG / 'cad' / 'reference'
MESH_DIR = PKG / 'meshes' / 'accessories' / 'cup_holder'
CONFIG_DIR = PKG / 'config' / 'accessories'
PKG_URI = 'package://pinky_cafe_description/meshes/accessories/cup_holder'
STL_TOL = (0.02, 0.1)  # linear (mm), angular (rad)
# Visual-only cup mesh. The cup is a solid of revolution, so it is meshed by revolving its
# exact half-section instead of with OCC's mesher: the circumference gets as many segments
# as the triangle budget allows (OCC put ~35 around the wall and most triangles in the rim).
CUP_PROFILE_DEFLECTION = 0.01  # mm, sampling of the half-section curves
CUP_MAX_TRIANGLES = 100_000
CUP_STEP = 'PET_Cup_V26.step'


def box(x, y, z):
    (x0, x1), (y0, y1), (z0, z1) = sorted(x), sorted(y), sorted(z)
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False) \
        .translate((x0, y0, z0))


def pocket_radius(p, z):
    """Pocket radius at height z (base_link): cup cone + clearance."""
    cup, pk, h = p['cup'], p['pocket'], p['holder']
    floor_z = heights(p)[0] + pk['floor_thickness']
    slope = math.tan(math.radians(cup['half_angle_deg']))
    return cup['body_radius'] + slope * (z - floor_z - cup['body_z']) + pk['clearance']


def heights(p):
    """Caster mounting face z (ground + caster height) and holder bottom z (recess depth
    lower, so the recess ceiling is the mounting face)."""
    c = p['casters']
    mount_z = p['holder']['ground_z'] + c['height']
    return mount_z, mount_z - c['recess_depth']


def layout(p):
    """Derived positions: pocket axis x, holder far face, caster poses (x, y, yaw)."""
    h, c = p['holder'], p['casters']
    r_top = pocket_radius(p, h['top_z'])
    cx = h['near_x'] - h['wall_near'] - r_top
    far_x = cx - r_top - h['wall_far']
    if c['layout'] != 'grid':
        raise SystemExit('only casters.layout: grid is supported')
    # yaw 90 deg: flange long axis along y. Recess half sizes (flange + offset):
    hx = c['flange_width'] / 2 + c['recess_offset']    # along x
    hy = c['flange_length'] / 2 + c['recess_offset']   # along y
    x_near = c['near_limit_x'] - hx
    x_far = far_x + c['recess_wall'] + hx
    y_c = h['half_width'] - c['recess_wall'] - hy
    if y_c - hy < c['recess_wall'] / 2:
        raise SystemExit('caster recesses of one row overlap: make the holder wider')
    if x_near - x_far < 2 * hx + c['recess_wall']:
        raise SystemExit('caster recesses of the two rows overlap: make the holder longer')
    yaw = math.pi / 2
    casters = [(x_near, y_c, yaw), (x_far, y_c, yaw), (x_far, -y_c, yaw), (x_near, -y_c, yaw)]
    return {'pocket_x': cx, 'far_x': far_x, 'r_top': r_top, 'casters': casters}


def caster_outline():
    """Outer wire of the caster flange's mounting face (its own frame, z = 0)."""
    caster = cq.importers.importStep(str(REF / 'ball_caster.step'))
    face = cq.Workplane().add(caster.solids().vals()).faces('<Z').val()
    return face.outerWire()


def hole_depth(p, cx, hx, hy, mount_z):
    """Pilot hole depth above the mounting face: the wanted depth, or less if the hole
    would come closer than pocket_skin to the cup pocket."""
    c, pk = p['casters'], p['pocket']
    floor_z = mount_z + pk['floor_thickness']
    want = c['pilot_depth']
    edge = math.hypot(hx - cx, hy) - c['pilot_diameter'] / 2 - c['pocket_skin']
    if edge >= pocket_radius(p, mount_z + want):
        return want
    return min(want, floor_z - c['pocket_skin'] - mount_z)


def build(p):
    h, pk, k, c = p['holder'], p['pocket'], p['hooks'], p['casters']
    lay = layout(p)
    cx, far_x = lay['pocket_x'], lay['far_x']
    mount_z, z0 = heights(p)
    z1, W = h['top_z'], h['half_width']
    floor_z = mount_z + pk['floor_thickness']

    # body: box with rounded vertical edges and a chamfered top edge
    body = box((far_x, h['near_x']), (-W, W), (z0, z1))
    body = body.edges('|Z and >X').fillet(h['corner_radius_near'])
    body = body.edges('|Z and <X').fillet(h['corner_radius_far'])
    if h.get('top_chamfer'):
        body = body.faces('>Z').edges().chamfer(h['top_chamfer'])

    # conical pocket (one cone from the floor to above the top) + 45 deg lead-in
    up = cq.Vector(0, 0, 1)
    r_floor = pocket_radius(p, floor_z)
    z_hi = z1 + 1.0
    cone = cq.Solid.makeCone(r_floor, pocket_radius(p, z_hi), z_hi - floor_z,
                             cq.Vector(cx, 0, floor_z), up)
    body = body.cut(cq.Workplane().add(cone))
    ch = pk.get('top_chamfer', 0.0)
    if ch:
        r_ch = pocket_radius(p, z1 - ch)
        lead = cq.Solid.makeCone(r_ch, r_ch + ch + 1.0, ch + 1.0,
                                 cq.Vector(cx, 0, z1 - ch), up)
        body = body.cut(cq.Workplane().add(lead))
    if pk.get('drain_diameter'):
        drain = cq.Solid.makeCylinder(pk['drain_diameter'] / 2, floor_z - z0 + 2,
                                      cq.Vector(cx, 0, z0 - 1), up)
        body = body.cut(cq.Workplane().add(drain))

    # notch for the robot's own caster fork (open at the bottom, 45 deg roof)
    cn = p.get('caster_notch')
    if cn and cn.get('depth'):
        xb, xf = h['near_x'] - cn['depth'], h['near_x'] + 1.0
        prof = [(xb, z0 - 1), (xf, z0 - 1), (xf, cn['top_z'] + (xf - xb)),
                (xb, cn['top_z'])]
        notch = cq.Workplane('XZ', origin=(0, cn['half_width'], 0)).polyline(prof).close() \
            .extrude(2 * cn['half_width'])
        body = body.cut(notch)

    # casters: locating recess (flange outline + offset) up to the mounting face, a tape
    # circle above it, and the pilot holes
    outline = caster_outline()
    depths = []
    for x, y, yaw in lay['casters']:
        wire = outline.rotate(cq.Vector(), up, math.degrees(yaw)).translate(cq.Vector(x, y, 0))
        wire = wire.offset2D(c['recess_offset'], 'arc')[0]
        recess = cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire.translate(
            cq.Vector(0, 0, z0 - 1))), cq.Vector(0, 0, mount_z - z0 + 1))
        body = body.cut(cq.Workplane().add(recess))
        if c.get('tape_depth'):
            tape = cq.Solid.makeCylinder(c['tape_diameter'] / 2, c['tape_depth'] + 1,
                                         cq.Vector(x, y, mount_z - 1), up)
            body = body.cut(cq.Workplane().add(tape))
        for s in (1, -1):
            hx = x + s * c['hole_spacing'] / 2 * math.cos(yaw)
            hy = y + s * c['hole_spacing'] / 2 * math.sin(yaw)
            d = hole_depth(p, cx, hx, hy, mount_z)
            depths.append(d)
            pilot = cq.Solid.makeCylinder(c['pilot_diameter'] / 2, mount_z + d - z0 + 1,
                                          cq.Vector(hx, hy, z0 - 1), up)
            body = body.cut(cq.Workplane().add(pilot))
    lay['hole_depths'] = depths

    # snap hooks (left side built, right side mirrored)
    r_in = k['standoff_radius'] + k['radial_clearance']
    r_out = r_in + k['hook_thickness']
    y_arm_out = k['standoff_y'] - r_in
    y_arm_in = y_arm_out - k['arm_thickness']
    # hook height exactly as bumper v1: between the plates with 0.2 mm above and below
    hz = (k['plate_gap_bottom_z'] + k['height_clearance'] / 2,
          k['plate_gap_top_z'] - k['height_clearance'] / 2)
    sx, sy = k['standoff_x'], k['standoff_y']

    # slot around the arm inside the holder: open at the face and the bottom,
    # gable roof (45 deg) so it prints without support
    ya, yb = y_arm_in - k['slot_inner_gap'], y_arm_out + k['slot_outer_gap']
    zt = hz[1] + k['slot_top_gap']
    gable = [(ya, z0 - 1), (yb, z0 - 1), (yb, zt), ((ya + yb) / 2, zt + (yb - ya) / 2),
             (ya, zt)]
    slot_len = h['near_x'] + 1 - k['arm_root_x']
    slot = cq.Workplane('YZ', origin=(k['arm_root_x'], 0, 0)).polyline(gable).close() \
        .extrude(slot_len)
    # arm: same height as the hook, one flat underside from the root to the tip
    arm = box((k['arm_root_x'] - 0.5, sx), (y_arm_in, y_arm_out), hz)

    r_mid, r_cap = (r_in + r_out) / 2, (r_out - r_in) / 2
    wrap = math.radians(k['wrap_deg']) - r_cap / r_mid
    a0, a1 = -math.pi / 2, -math.pi / 2 + wrap   # from the inner side towards +x (robot)
    am = (a0 + a1) / 2

    def pol(r, a):
        return (sx + r * math.cos(a), sy + r * math.sin(a))

    hook = (cq.Workplane('XY', origin=(0, 0, hz[0])).moveTo(*pol(r_in, a0))
            .threePointArc(pol(r_in, am), pol(r_in, a1)).lineTo(*pol(r_out, a1))
            .threePointArc(pol(r_out, am), pol(r_out, a0)).close().extrude(hz[1] - hz[0]))
    tip = cq.Workplane('XY', origin=(0, 0, hz[0])).center(*pol(r_mid, a1)).circle(r_cap) \
        .extrude(hz[1] - hz[0])
    left = arm.union(hook).union(tip)

    # cradle on the holder side of the standoff: a band of hook thickness that follows the
    # standoff circle from the arm (-90 deg) round the holder side up to cradle_end_deg, with
    # a full round tip like the hook. Its back is cut cradle_gap short of the holder face so
    # it belongs to the arm only (the arm still bends).
    e0 = -math.pi / 2
    e1 = math.radians(k['cradle_end_deg']) - 2 * math.pi + r_cap / r_mid   # the other way
    em = (e0 + e1) / 2
    cradle = (cq.Workplane('XY', origin=(0, 0, hz[0])).moveTo(*pol(r_in, e0))
              .threePointArc(pol(r_in, em), pol(r_in, e1)).lineTo(*pol(r_out, e1))
              .threePointArc(pol(r_out, em), pol(r_out, e0)).close().extrude(hz[1] - hz[0]))
    ctip = cq.Workplane('XY', origin=(0, 0, hz[0])).center(*pol(r_mid, e1)).circle(r_cap) \
        .extrude(hz[1] - hz[0])
    cradle = cradle.union(ctip).cut(box((sx - 10, h['near_x'] + k['cradle_gap']),
                                        (sy - 10, sy + 10), (hz[0] - 1, hz[1] + 1)))
    left = left.union(cradle)
    # keep the arm out of the tape circles (it runs over the near casters)
    if c.get('tape_depth'):
        for x, y, yaw in lay['casters']:
            left = left.cut(cq.Workplane().add(cq.Solid.makeCylinder(
                c['tape_diameter'] / 2, c['tape_depth'] + 1, cq.Vector(x, y, mount_z - 1), up)))
    for part in (slot, slot.mirror('XZ')):
        body = body.cut(part)
    body = body.union(left).union(left.mirror('XZ'))

    solid = body.clean().val()
    return solid, lay


def mass_props(solid, density_g_cm3, fill):
    """Mass (kg), centre of mass (mm) and inertia about it (kg m^2) of a solid."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(solid.wrapped, g)
    rho = density_g_cm3 * fill * 1e-6           # kg / mm^3
    com = g.CentreOfMass()
    mat = g.MatrixOfInertia()                     # mm^5 about the centre of mass
    inertia = [[mat.Value(i, j) * rho * 1e-6 for j in (1, 2, 3)] for i in (1, 2, 3)]
    return g.Mass() * rho, (com.X(), com.Y(), com.Z()), inertia


def cup_profile(solid, deflection):
    """Closed (r, z) loop of the solid's half-section in the x >= 0, y = 0 half-plane."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.GCPnts import GCPnts_QuasiUniformDeflection
    # half-plane x >= 0 only, so edges that cross the axis (the bottom discs) are cut there
    bb = solid.BoundingBox()
    half = cq.Face.makeFromWires(cq.Wire.makePolygon(
        [cq.Vector(0, 0, bb.zmin - 1), cq.Vector(bb.xlen + 10, 0, bb.zmin - 1),
         cq.Vector(bb.xlen + 10, 0, bb.zmax + 1), cq.Vector(0, 0, bb.zmax + 1)], close=True))
    sec = BRepAlgoAPI_Section(solid.wrapped, half.wrapped)
    sec.Build()
    pieces = []
    for e in cq.Shape.cast(sec.Shape()).Edges():
        d = GCPnts_QuasiUniformDeflection(BRepAdaptor_Curve(e.wrapped), deflection)
        pts = [d.Value(i) for i in range(1, d.NbPoints() + 1)]
        pieces.append([(max(q.X(), 0.0), q.Z()) for q in pts])
    # chain the edges end to end
    loop = pieces.pop(0)
    close = lambda a, b: math.dist(a, b) < 1e-4  # noqa: E731
    while pieces:
        for i, pc in enumerate(pieces):
            if close(loop[-1], pc[0]):
                loop += pc[1:]
            elif close(loop[-1], pc[-1]):
                loop += pc[::-1][1:]
            else:
                continue
            pieces.pop(i)
            break
        else:
            raise RuntimeError('cup half-section is not one closed loop')
    if close(loop[0], loop[-1]):
        loop.pop()
    elif not (loop[0][0] < 1e-6 and loop[-1][0] < 1e-6):
        # an open chain is only valid if both ends lie on the axis (closed there by revolving)
        raise RuntimeError('cup half-section does not close')
    return [(0.0 if r < 1e-6 else r, z) for r, z in loop]


def revolve_to_stl(profile, path, max_triangles):
    """Revolve a closed (r, z) loop about z into a binary STL, within the triangle budget.
    Returns (segments, triangles). Points on the axis become a single vertex (no slivers)."""
    import struct
    n = len(profile)
    seg = max_triangles // (2 * n) // 8 * 8
    tris = []
    ring = lambda k: [(r * math.cos(2 * math.pi * k / seg),  # noqa: E731
                       r * math.sin(2 * math.pi * k / seg), z) for r, z in profile]
    rings = [ring(k) for k in range(seg)]
    for k in range(seg):
        a, b = rings[k], rings[(k + 1) % seg]
        for i in range(n):
            j = (i + 1) % n
            for t in ((a[i], b[i], b[j]), (a[i], b[j], a[j])):
                if len({t[0], t[1], t[2]}) == 3:
                    tris.append(t)
    # orient outward: the loop direction decides, so check the signed volume once
    vol = sum(p[0] * (q[1] * w[2] - q[2] * w[1]) - p[1] * (q[0] * w[2] - q[2] * w[0])
              + p[2] * (q[0] * w[1] - q[1] * w[0]) for p, q, w in tris)
    if vol < 0:
        tris = [(p, w, q) for p, q, w in tris]
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'wb') as f:
        f.write(b'revolved cup half-section'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for p, q, w in tris:
            ux, uy, uz = (q[i] - p[i] for i in range(3))
            vx, vy, vz = (w[i] - p[i] for i in range(3))
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            ln = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(struct.pack('<12fH', nx / ln, ny / ln, nz / ln, *p, *q, *w, 0))
    return seg, len(tris)


def export_stl(shape, path, tol=STL_TOL):
    path.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(cq.Workplane().add(shape), str(path), cq.exporters.ExportTypes.STL,
                        tolerance=tol[0], angularTolerance=tol[1])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('params', type=Path, nargs='?', default=HERE / 'cup_holder_v1.yaml')
    args = ap.parse_args()
    p = yaml.safe_load(args.params.read_text())
    name = p['name']

    solid, lay = build(p)
    if not solid.isValid():
        raise SystemExit('the B-rep solid is not valid')

    step = HERE / f'{name}.step'
    cq.exporters.export(cq.Workplane().add(solid), str(step), cq.exporters.ExportTypes.STEP)
    mount_z, z0 = heights(p)
    export_stl(solid.translate(cq.Vector(0, 0, -z0)),
               HERE / f'{name}_print.stl')
    export_stl(solid, MESH_DIR / f'{name}.stl')

    # reference parts as meshes (their own frames, mm)
    caster = cq.importers.importStep(str(REF / 'ball_caster.step'))
    export_stl(cq.Compound.makeCompound(caster.solids().vals()), MESH_DIR / 'ball_caster.stl')
    cup = cq.importers.importStep(str(REF / CUP_STEP))
    seg, ntri = revolve_to_stl(cup_profile(cup.solids().val(), CUP_PROFILE_DEFLECTION),
                               MESH_DIR / 'pet_cup.stl', CUP_MAX_TRIANGLES)
    print(f'pet_cup.stl: {seg} segments around, {ntri} triangles')

    mat = p['material']
    mass, com, inertia = mass_props(solid, mat['density_g_cm3'], mat['fill_fraction'])
    h, c, pk = p['holder'], p['casters'], p['pocket']
    floor_z = mount_z + pk['floor_thickness']
    mm = 1e-3
    cfg = {'cup_holder': {
        'mass': round(mass, 5),
        'com': [round(v * mm, 5) for v in com],
        'inertia': {'ixx': float(f'{inertia[0][0]:.6g}'), 'ixy': float(f'{inertia[0][1]:.6g}'),
                    'ixz': float(f'{inertia[0][2]:.6g}'), 'iyy': float(f'{inertia[1][1]:.6g}'),
                    'iyz': float(f'{inertia[1][2]:.6g}'), 'izz': float(f'{inertia[2][2]:.6g}')},
        'mesh': f'{PKG_URI}/{name}.stl',
        'color': p['colors']['holder'],
        'caster_mesh': f'{PKG_URI}/ball_caster.stl',
        'caster_color': p['colors']['caster'],
        'caster_mass': c['mass'],
        'caster_ball_radius': 0.005,
        'caster_ball_drop': round(c['height'] * mm - 0.005, 5),  # flange face -> ball centre
        # flange face centre on the recess ceiling; the caster is flipped (roll pi), dome down
        'casters': [[round(x * mm, 5), round(y * mm, 5), round(mount_z * mm, 5),
                     round(yaw, 6)] for x, y, yaw in lay['casters']],
        'cup_mesh': f'{PKG_URI}/pet_cup.stl',
        'cup_color': p['colors']['cup'],
        'cup_origin': [round(lay['pocket_x'] * mm, 5), 0.0, round(floor_z * mm, 5)],
        'cup_mass': 0.01,
    }}
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    out_cfg = CONFIG_DIR / f'{name}.yaml'
    header = (f'# {name} for urdf/accessories/cup_holder.urdf.xacro.\n'
              f'# GENERATED by cad/cup_holder/build_cup_holder.py from '
              f'cad/cup_holder/{name}.yaml: do not edit by hand.\n'
              '# Units: m, kg. Holder mesh and link frame = base_link. Mass from the CAD '
              'volume x PLA density x fill fraction.\n')
    out_cfg.write_text(header + yaml.safe_dump(cfg, sort_keys=False))

    bb = solid.BoundingBox()
    print(f'{name}: faces {len(solid.Faces())}, volume {solid.Volume() / 1000:.1f} cm^3, '
          f'mass ~{mass * 1000:.0f} g (fill {mat["fill_fraction"]})')
    print(f'bounds mm x[{bb.xmin:.2f},{bb.xmax:.2f}] y[{bb.ymin:.2f},{bb.ymax:.2f}] '
          f'z[{bb.zmin:.2f},{bb.zmax:.2f}]')
    print(f'pocket axis x {lay["pocket_x"]:.2f}, floor z {floor_z:.1f}, '
          f'rim diameter {2 * lay["r_top"]:.2f}, depth {h["top_z"] - floor_z:.1f}')
    for i, (x, y, yaw) in enumerate(lay['casters']):
        print(f'caster {i}: ({x:.2f}, {y:.2f}) yaw {math.degrees(yaw):.0f}, hole depths '
              f'{lay["hole_depths"][2 * i]:.1f} / {lay["hole_depths"][2 * i + 1]:.1f}')
    print(f'mounting face z {mount_z:.2f} (ground {h["ground_z"]} + caster {c["height"]}), '
          f'holder bottom z {z0:.2f}')
    print('wrote', step, out_cfg, sep='\n  ')


if __name__ == '__main__':
    main()
