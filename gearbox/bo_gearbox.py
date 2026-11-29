"""3D-printable BO / TT-style gear motor gearbox, 1:48, for a 130-size DC motor.

Everything is printable: housing tray, lid with motor sleeve, motor pinion, two compound
gears, output gear and a double-D output shaft that fits standard TT / BO robot wheels.

Gear train (module 1.0, 20 deg pressure angle, 12-tooth pinions with +0.3 profile shift
so they are not undercut, mating gears -0.3 so centre distances stay standard):

    motor 12T -> 36T  (3:1)   compound A: 36T + 12T
          12T -> 48T  (4:1)   compound B: 48T + 12T
          12T -> 48T  (4:1)   output gear on the D-shaft       total 48:1

Layers along Z, floor at z=0 (motor enters through the lid, at the top):
    layer A (13.8..18.8)  motor pinion  + 36T of compound A
    layer B ( 8.4..13.8)  12T of compound A + 48T of compound B
    layer C ( 3.0.. 8.4)  12T of compound B + output 48T

Nothing to buy but the motor: a 130 DC motor (FA-130 / RF-130 style, 2 mm shaft).
Every other part is printed, including the 6 round 4 mm pins: 2 are the axles the
compound gears turn on, and 4 press through the lugs to hold the lid on.

Units mm, +Z up.  Run:  python gearbox/bo_gearbox.py
    -> gearbox/out/bo_gearbox_ALL_PARTS.3mf (every part on one print plate)
       gearbox/out/bo_gearbox_assembly.step (every part, assembled and labelled)
       gearbox/out/<part>.stl (each part alone, already in its print orientation)
"""

import math
from pathlib import Path

import build123d as bd
import numpy as np

# ---------------------------------------------------------------- parameters
M = 1.0  # module
PA = math.radians(20)  # pressure angle
BACKLASH = 0.20  # mm removed from each tooth's thickness (printing clearance)
MIN_TOP_LAND = 0.4  # mm, narrowest tooth tip that still prints cleanly
SHIFT = 0.3  # profile shift: +SHIFT on 12T pinions, -SHIFT on their mates

FLOOR = 2.5  # tray floor thickness
LID = 2.5  # lid thickness
LID_Z = 19.3  # underside of the lid / top of the tray walls
WALL = 2.0
CAVITY_MARGIN = 1.5  # radial clearance from gear tips to the inner wall

LAYER_C = (3.0, 8.4)
LAYER_B = (8.4, 13.8)
LAYER_A = (13.8, 18.8)
GEAR_FACE = 5.0  # face width of the large gears

PIN_D = 4.0  # printed round pins: gear axles and lid pins
PIN_FLAT = 0.3  # pins print lying down; this thin flat along one side sits on the bed
PIN_HOLE = 4.1  # pin hole in tray and lid: snug press fit once printed
AXLE_HOLE = 4.5  # gear bore on a pin: turns freely
MOTOR_SHAFT_BORE = 1.9  # press fit on a 2.0 mm motor shaft
MOTOR_BOSS_HOLE = 6.6  # 130 motor front bushing boss (~6.15 mm)
MOTOR_DIA, MOTOR_FLATS = 20.1, 15.1  # 130 motor can: round 20.1, across flats 15.1
MOTOR_FIT = 0.3  # clearance in the sleeve
SLEEVE_WALL, SLEEVE_LEN = 1.8, 16.0

D_SHAFT, D_FLATS = 5.4, 3.7  # TT / BO wheel shaft: 5.4 round, 3.7 across the flats
D_FIT = 0.05  # D-bore in the output gear: snug, so gear and shaft stay together
SHAFT_JOURNAL = 5.9  # hole in floor and lid the D-shaft turns in
SHAFT_OUT = 9.0  # shaft length beyond the housing on each side

# axes: motor, compound A, compound B, output (equilateral layout: every mesh 24 or 30 mm)
P_MOTOR = np.array([0.0, 0.0])
P_A = np.array([24.0, 0.0])
P_B = P_A + 30.0 * np.array([math.cos(math.radians(60)), math.sin(math.radians(60))])
P_OUT = np.array([54.0, 0.0])


# ---------------------------------------------------------------- involute gears
def inv(a):
    return math.tan(a) - a


def gear_profile(z, x=0.0, m=M, backlash=BACKLASH, n_flank=14, n_arc=5):
    """Closed 2D outline (list of (x, y)) of an involute spur gear, tooth 0 on +X."""
    r = m * z / 2
    rb = r * math.cos(PA)
    ra = r + m * (1 + x)
    rf = r - m * (1.25 - x)
    s = m * (math.pi / 2 + 2 * x * math.tan(PA)) - backlash
    psi = s / (2 * r)  # half tooth angle at the pitch circle

    def theta(rho):  # half angular width of the tooth at radius rho
        if rho <= rb:
            return psi + inv(PA)
        return psi + inv(PA) - inv(math.acos(rb / rho))

    # tip shortening: trim the outside diameter until the top land is printable
    ra_nominal = ra
    while 2 * theta(ra) * ra < MIN_TOP_LAND:
        ra -= 0.02
    assert ra_nominal - ra < 0.4 * m, f"{z}T: too much tip shortening"
    radii = np.linspace(max(rf, rb * 0.999), ra, n_flank)
    if rf < rb:
        radii = np.concatenate([[rf], radii])
    pts = []
    pitch = 2 * math.pi / z
    for i in range(z):
        c = i * pitch
        flank_l = [(rho, c - theta(rho)) for rho in radii]
        flank_r = [(rho, c + theta(rho)) for rho in radii[::-1]]
        tip = [(ra, a) for a in np.linspace(c - theta(ra), c + theta(ra), n_arc)[1:-1]]
        root_start, root_end = c + theta(rf), c + pitch - theta(rf)
        root = [(rf, a) for a in np.linspace(root_start, root_end, n_arc)[1:-1]]
        pts += flank_l + tip + flank_r + root
    return [(rho * math.cos(a), rho * math.sin(a)) for rho, a in pts], ra


def spur(z, x, z0, z1, bore=None, rot_deg=0.0):
    """Gear solid between z0 and z1, rotated rot_deg about its axis (at the origin)."""
    pts, ra = gear_profile(z, x)
    face = bd.Polygon(*pts, align=None)
    g = bd.extrude(face, amount=z1 - z0, dir=(0, 0, 1)).moved(bd.Location((0, 0, z0)))
    if rot_deg:
        g = g.rotate(bd.Axis.Z, rot_deg)
    if bore:
        g = g - bd.Cylinder(bore / 2, 100)
    return g, ra


def d_profile(dia, flats, z0, z1):
    h = z1 - z0
    c = bd.Cylinder(dia / 2, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    b = bd.Box(dia + 2, flats, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return (c & b).moved(bd.Location((0, 0, z0)))


def at(shape, p):
    return shape.moved(bd.Location((float(p[0]), float(p[1]), 0)))


def ang(a, b):
    d = b - a
    return math.degrees(math.atan2(d[1], d[0]))


def phase_tooth_toward(direction_deg):
    """Rotation that puts a tooth centre on direction_deg."""
    return direction_deg


def phase_space_toward(direction_deg, z):
    """Rotation that puts a tooth gap on direction_deg."""
    return direction_deg + 180.0 / z


# ---------------------------------------------------------------- parts
def build():
    parts = {}
    zc0, zc1 = LAYER_C
    zb0, zb1 = LAYER_B
    za0, za1 = LAYER_A

    # motor pinion: 12T, layer A, tooth toward compound A
    p0, ra_p = spur(12, SHIFT, za0, za1, MOTOR_SHAFT_BORE, phase_tooth_toward(ang(P_MOTOR, P_A)))
    parts["motor_pinion"] = at(p0, P_MOTOR)

    # compound A: 36T in layer A (gap toward motor) + 12T in layer B (tooth toward B)
    g1, ra36 = spur(36, -SHIFT, za0, za1, None, phase_space_toward(ang(P_A, P_MOTOR), 36))
    p1, _ = spur(12, SHIFT, zb0, za0, None, phase_tooth_toward(ang(P_A, P_B)))
    parts["compound_a_36_12"] = at((g1 + p1) - bd.Cylinder(AXLE_HOLE / 2, 100), P_A)

    # compound B: 48T in layer B (gap toward A) + 12T in layer C (tooth toward output)
    g2, ra48 = spur(48, -SHIFT, zb0, zb0 + GEAR_FACE, None, phase_space_toward(ang(P_B, P_A), 48))
    p2, _ = spur(12, SHIFT, zc0, zb0, None, phase_tooth_toward(ang(P_B, P_OUT)))
    parts["compound_b_48_12"] = at((g2 + p2) - bd.Cylinder(AXLE_HOLE / 2, 100), P_B)

    # output gear: 48T in layer C (gap toward B) + hub up to the lid, D-bore for the shaft
    g3, _ = spur(48, -SHIFT, zc0, zc0 + GEAR_FACE, None, phase_space_toward(ang(P_OUT, P_B), 48))
    hub = bd.Cylinder(4.0, LID_Z - 0.3 - (zc0 + GEAR_FACE),
                      align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).moved(
        bd.Location((0, 0, zc0 + GEAR_FACE)))
    out_gear = (g3 + hub) - d_profile(D_SHAFT + 2 * D_FIT, D_FLATS + 2 * D_FIT, 0, 30)
    parts["output_gear_48"] = at(out_gear, P_OUT)

    # output shaft: double-D through the whole box, SHAFT_OUT beyond each face
    top = LID_Z + LID
    parts["output_shaft"] = at(d_profile(D_SHAFT, D_FLATS, -SHAFT_OUT, top + SHAFT_OUT), P_OUT)

    # spacer on compound B's axle, above the 48T, keeps it from lifting
    sp0, sp1 = zb0 + GEAR_FACE + 0.2, LID_Z - 0.2
    spacer = bd.Cylinder(3.5, sp1 - sp0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    spacer = spacer.moved(bd.Location((0, 0, sp0))) - bd.Cylinder(AXLE_HOLE / 2, 100)
    parts["axle_spacer"] = at(spacer, P_B)

    # ---- housing outline: convex hull of the gear envelopes
    from shapely.geometry import Point
    from shapely.ops import unary_union

    env = [(P_MOTOR, 13.5), (P_A, ra36 + CAVITY_MARGIN), (P_B, ra48 + CAVITY_MARGIN),
           (P_OUT, ra48 + CAVITY_MARGIN)]
    cavity2d = unary_union([Point(*p).buffer(r, 128) for p, r in env]).convex_hull
    outer2d = cavity2d.buffer(WALL, 64)

    def prism(poly, z0, z1):
        pts = list(poly.exterior.coords)[:-1]
        face = bd.Polygon(*pts, align=None)
        return bd.extrude(face, amount=z1 - z0, dir=(0, 0, 1)).moved(bd.Location((0, 0, z0)))

    # four lugs (closing screws, also the chassis mounting holes)
    cen = np.array(cavity2d.centroid.coords[0])
    lugs = []
    for deg in (180, 0, 75, -70):
        d = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
        far = cen + d * 200
        from shapely.geometry import LineString
        hit = LineString([cen, far]).intersection(outer2d.exterior)
        hp = np.array(hit.coords[0]) if hit.geom_type == "Point" else np.array(hit.geoms[0].coords[0])
        lugs.append(hp + d * 2.5)

    def lug_solids(z0, z1, r=4.5):
        s = None
        for p in lugs:
            c = at(bd.Cylinder(r, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
                   .moved(bd.Location((0, 0, z0))), p)
            s = c if s is None else s + c
        return s

    def holes(points, dia, z0=-1, z1=40):
        s = None
        for p in points:
            c = at(bd.Cylinder(dia / 2, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
                   .moved(bd.Location((0, 0, z0))), p)
            s = c if s is None else s + c
        return s

    # ---- tray: floor + walls, with a spacer pillar under compound A and thrust washers
    tray = prism(outer2d, 0, LID_Z) + lug_solids(0, LID_Z)
    tray = tray - prism(cavity2d, FLOOR, LID_Z + 1)
    pillar = bd.Cylinder(3.5, zb0 - 0.3 - FLOOR, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    tray = tray + at(pillar.moved(bd.Location((0, 0, FLOOR))), P_A)
    for p, r in ((P_B, 3.5), (P_OUT, 4.5)):
        washer = bd.Cylinder(r, 0.3, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        tray = tray + at(washer.moved(bd.Location((0, 0, FLOOR))), p)
    tray = tray - holes([P_A, P_B] + lugs, PIN_HOLE) - holes([P_OUT], SHAFT_JOURNAL)
    parts["housing_tray"] = tray

    # ---- lid: plate + motor sleeve on top
    lid = prism(outer2d, LID_Z, LID_Z + LID) + lug_solids(LID_Z, LID_Z + LID)
    w_in, f_in = MOTOR_DIA + MOTOR_FIT, MOTOR_FLATS + MOTOR_FIT
    def stadium(dia, flats, z0, h):
        c = bd.Cylinder(dia / 2, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        b = bd.Box(dia + 2, flats, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        return (c & b).moved(bd.Location((0, 0, z0)))
    top = LID_Z + LID
    sleeve = stadium(w_in + 2 * SLEEVE_WALL, f_in + 2 * SLEEVE_WALL, top, SLEEVE_LEN)
    sleeve = sleeve - stadium(w_in, f_in, top, SLEEVE_LEN + 1)
    # slot in the sleeve wall for the motor terminals' wires / to flex for a snug fit
    sleeve = sleeve - bd.Box(30, 4, SLEEVE_LEN - 4, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN)).moved(
        bd.Location((0, 0, top + 4)))
    lid = lid + at(sleeve, P_MOTOR)
    lid = lid - holes([P_A, P_B] + lugs, PIN_HOLE) - holes([P_OUT], SHAFT_JOURNAL)
    lid = lid - holes([P_MOTOR], MOTOR_BOSS_HOLE)
    parts["housing_lid"] = lid

    # printed round pins, floor bottom to lid top: 2 gear axles + 4 lid pins in the lugs
    for name, p in [("pin_axle_a", P_A), ("pin_axle_b", P_B)] + [
            (f"pin_lug_{i + 1}", q) for i, q in enumerate(lugs)]:
        parts[name] = at(round_pin(0, top), p)

    return parts, dict(cavity=cavity2d, lugs=lugs)


def round_pin(z0, z1):
    """Round pin of PIN_D along Z, with a PIN_FLAT flat on its -Y side to print lying down."""
    h = z1 - z0
    pin = bd.Cylinder(PIN_D / 2, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    cut = bd.Box(PIN_D + 2, PIN_D, h + 2, align=(bd.Align.CENTER, bd.Align.MAX, bd.Align.MIN))
    pin = pin - cut.moved(bd.Location((0, -(PIN_D / 2 - PIN_FLAT), -1)))
    return pin.moved(bd.Location((0, 0, z0)))


# print orientation for each part (placed on the bed, z >= 0)
def print_pose(name, shape):
    if name in ("compound_a_36_12", "compound_b_48_12"):
        shape = shape.rotate(bd.Axis.X, 180)  # big gear on the bed
    elif name == "output_shaft" or name.startswith("pin_"):
        shape = shape.rotate(bd.Axis.X, 90)  # lie on a flat: strongest along its length
    elif name == "housing_lid":
        pass  # inner face on the bed, sleeve up
    bb = shape.bounding_box()
    return shape.moved(bd.Location((-bb.center().X, -bb.center().Y, -bb.min.Z)))


def check(parts):
    """Every pair of parts must share no volume in the assembled position."""
    names = list(parts)
    worst = 0.0
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if not parts[a].bounding_box().overlaps(parts[b].bounding_box()):
                continue
            v = (parts[a] & parts[b]).volume
            worst = max(worst, v)
            if v > 1e-3:
                print(f"  INTERFERENCE {a} x {b}: {v:.3f} mm^3")
    return worst


def main():
    out = Path(__file__).parent / "out"
    out.mkdir(parents=True, exist_ok=True)
    parts, info = build()

    for n, s in parts.items():
        assert s.is_valid, f"{n} invalid"
        assert len(s.solids()) == 1, f"{n} has {len(s.solids())} solids"
    worst = check(parts)
    print(f"interference check: worst overlap {worst:.4f} mm^3")
    assert worst < 1e-3, "parts collide"

    bb = (parts["housing_tray"] + parts["housing_lid"]).bounding_box()
    print(f"housing: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm (lid sleeve included)")
    print("ratio: (36/12) * (48/12) * (48/12) = %.0f : 1" % (36 / 12 * 48 / 12 * 48 / 12))

    colors = dict(housing_tray="#f2c230", housing_lid="#f2c230", motor_pinion="#ffffff",
                  compound_a_36_12="#ffffff", compound_b_48_12="#ffffff",
                  output_gear_48="#ffffff", output_shaft="#ffffff", axle_spacer="#cccccc")
    asm = []
    for n, s in parts.items():
        s.label, s.color = n, bd.Color(colors.get(n, "#dddddd"))
        asm.append(s)
        printable = print_pose(n, s)
        bd.export_stl(printable, str(out / f"{n}.stl"), tolerance=0.01, angular_tolerance=0.1)
    bd.export_step(bd.Compound(children=asm, label="bo_gearbox"), str(out / "bo_gearbox_assembly.step"))
    write_plate(parts, out / "bo_gearbox_ALL_PARTS.3mf")
    print(f"wrote {len(parts)} print-ready STLs, bo_gearbox_assembly.step and the all-parts 3MF to {out}")


def write_plate(parts, path, gap=5.0, bed=220.0):
    """ONE 3MF with every part, each in its print pose, packed onto one bed.

    Column 1: housing tray above the lid.  Column 2: rows of gears, small parts, pins.
    """
    posed = {n: print_pose(n, s) for n, s in parts.items()}
    size = {n: s.bounding_box().size for n, s in posed.items()}
    corner = {}  # min-corner (x, y) of each part on the plate
    corner["housing_tray"] = (0.0, 0.0)
    corner["housing_lid"] = (0.0, size["housing_tray"].Y + gap)
    x2 = max(size["housing_tray"].X, size["housing_lid"].X) + gap
    x = x2
    for n in ("compound_b_48_12", "output_gear_48"):
        corner[n] = (x, 0.0)
        x += size[n].X + gap
    y = max(size["compound_b_48_12"].Y, size["output_gear_48"].Y) + gap
    x = x2
    for n in ("compound_a_36_12", "motor_pinion", "axle_spacer", "output_shaft"):
        corner[n] = (x, y)
        x += size[n].X + gap
    y += max(size[n].Y for n in ("compound_a_36_12", "motor_pinion", "axle_spacer",
                                 "output_shaft")) + gap
    x = x2
    for n in sorted(k for k in parts if k.startswith("pin_")):
        corner[n] = (x, y)
        x += size[n].X + gap
    assert set(corner) == set(parts), "every part needs a place on the plate"

    placed = []
    for n, s in posed.items():
        bb = s.bounding_box()
        cx, cy = corner[n]
        p = s.moved(bd.Location((cx - bb.min.X, cy - bb.min.Y, 0)))
        p.label = n
        placed.append(p)
    whole = bd.Compound(children=placed).bounding_box()
    shift = bd.Location((-whole.center().X, -whole.center().Y, 0))
    placed = [p.moved(shift) for p in placed]
    for p, n in zip(placed, posed):
        p.label = n

    assert check({p.label: p for p in placed}) < 1e-3, "parts overlap on the plate"
    print(f"print plate: {whole.size.X:.0f} x {whole.size.Y:.0f} mm, {len(placed)} parts")
    assert whole.size.X <= bed and whole.size.Y <= bed, f"plate does not fit a {bed:.0f} mm bed"

    mesher = bd.Mesher()
    for p in placed:
        mesher.add_shape(p, linear_deflection=0.01, angular_deflection=0.1)
    mesher.write(str(path))


if __name__ == "__main__":
    main()
