"""Compact 3D-printable BO / TT-style gear motor gearbox, 1:48, for a 130-size DC motor.

Smaller version of bo_gearbox.py. It uses finer teeth (module 0.8), and, as in a real TT
gearbox, every gear sits on just two axles: the intermediate compound gear spins freely on
the output shaft itself.

    motor 12T -> 48T  (4:1)   compound Y (spins on the output shaft): 48T + 15T
          15T -> 45T  (3:1)   compound X (on an M3 axle):             45T + 12T
          12T -> 48T  (4:1)   output gear, keyed on the double-D shaft     total 48:1

Every mesh has the same 24 mm centre distance (12+48 = 15+45 = 60 teeth x 0.8 / 2).
12T pinions carry +0.3 profile shift and 15T +0.2 (no undercut); their mates the opposite.

Layers along Z, floor at z=0, motor enters through the lid at the top:
    L1 (12.3..16.8)  motor pinion  + 48T of compound Y
    L2 ( 7.4..12.3)  15T of compound Y + 45T of compound X
    L3 ( 2.5.. 7.4)  12T of compound X + output 48T

The output shaft (fits BO/TT wheels) comes out under the floor, on the side away from
the motor. Hardware: 130 DC motor (2 mm shaft), 5 x M3x25 screws + nuts.

Run:  python gearbox/bo_gearbox_compact.py
  -> gearbox/out_compact/<part>.stl (print orientation) + bo_gearbox_compact_assembly.step
"""

import math
import sys
from pathlib import Path

import build123d as bd
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from bo_gearbox import at, d_profile, gear_profile  # noqa: E402  (shared involute code)

# ---------------------------------------------------------------- parameters
M = 0.8  # module
BACKLASH = 0.15  # mm removed from each tooth (printing clearance)
CD = M * 60 / 2  # centre distance of every mesh = 24 mm

FLOOR, LID = 2.0, 2.0
L3, L2, L1 = (2.5, 7.4), (7.4, 12.3), (12.3, 16.8)
FACE = 4.5  # face width of the large gears
LID_Z = 17.3  # underside of the lid
WALL = 1.8
CAVITY_MARGIN = 1.2

AXLE_HOLE = 3.4  # free-running bore on the M3 axle
SCREW_CLEAR = 3.3
MOTOR_SHAFT_BORE = 1.9  # press fit on the 2.0 mm motor shaft
MOTOR_BOSS_HOLE = 6.6
MOTOR_DIA, MOTOR_FLATS, MOTOR_FIT = 20.1, 15.1, 0.3
SLEEVE_WALL, SLEEVE_LEN = 1.8, 16.0
MOTOR_SHAFT_REACH = 9.5  # how far a 130 motor shaft can poke in from the lid top

D_SHAFT, D_FLATS, D_FIT = 5.4, 3.7, 0.15
ROUND_BORE = 5.75  # compound Y spins on the D-shaft's round faces
SHAFT_JOURNAL = 5.9
SHAFT_OUT = 9.0  # output shaft length below the floor

# axes: output shaft Y at the origin; motor M and compound X both 24 mm away, 55 deg apart
HALF = math.radians(27.5)
P_Y = np.array([0.0, 0.0])
P_M = CD * np.array([-math.cos(HALF), -math.sin(HALF)])
P_X = CD * np.array([-math.cos(HALF), math.sin(HALF)])


def spur(z, x, z0, z1, rot_deg=0.0):
    pts, ra = gear_profile(z, x, m=M, backlash=BACKLASH)
    face = bd.Polygon(*pts, align=None)
    g = bd.extrude(face, amount=z1 - z0, dir=(0, 0, 1)).moved(bd.Location((0, 0, z0)))
    return g.rotate(bd.Axis.Z, rot_deg), ra


def cyl(r, z0, z1):
    return bd.Cylinder(r, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)).moved(
        bd.Location((0, 0, z0)))


def ang(a, b):
    d = b - a
    return math.degrees(math.atan2(d[1], d[0]))


def tooth_to(a, b):  # put a tooth of the gear at a on the line toward b
    return ang(a, b)


def gap_to(a, b, z):  # put a tooth space of the gear at a on the line toward b
    return ang(a, b) + 180.0 / z


def build():
    parts = {}
    top = LID_Z + LID

    # motor pinion, layer L1
    p0, _ = spur(12, 0.3, *L1, rot_deg=tooth_to(P_M, P_Y))
    parts["motor_pinion"] = at(p0 - cyl(MOTOR_SHAFT_BORE / 2, -1, 40), P_M)

    # compound Y: 48T (L1, from the motor) + 15T (L2), round bore spinning on the output shaft
    g48a, ra48 = spur(48, -0.3, *L1, rot_deg=gap_to(P_Y, P_M, 48))
    p15, _ = spur(15, 0.2, *L2, rot_deg=tooth_to(P_Y, P_X))
    parts["compound_y_48_15"] = at(g48a + p15 - cyl(ROUND_BORE / 2, -1, 40), P_Y)

    # compound X: 45T (L2) + 12T (L3) on an M3 axle
    g45, ra45 = spur(45, -0.2, L2[0], L2[0] + FACE, rot_deg=gap_to(P_X, P_Y, 45))
    p12, _ = spur(12, 0.3, *L3, rot_deg=tooth_to(P_X, P_Y))
    parts["compound_x_45_12"] = at(g45 + p12 - cyl(AXLE_HOLE / 2, -1, 40), P_X)

    # output gear: 48T (L3) keyed on the D-shaft
    g48b, _ = spur(48, -0.3, L3[0], L3[0] + FACE, rot_deg=gap_to(P_Y, P_X, 48))
    dbore = d_profile(D_SHAFT + 2 * D_FIT, D_FLATS + 2 * D_FIT, -1, 40)
    parts["output_gear_48"] = at(g48b - dbore, P_Y)

    # output shaft: from SHAFT_OUT below the floor up to flush with the lid top
    parts["output_shaft"] = at(d_profile(D_SHAFT, D_FLATS, -SHAFT_OUT, top), P_Y)

    # spacer on the X axle between the 45T and the lid
    parts["axle_spacer"] = at(cyl(2.9, L2[0] + FACE + 0.2, LID_Z - 0.2) - cyl(AXLE_HOLE / 2, -1, 40), P_X)

    # clearances that keep the stacked layout collision-free
    assert ra48 + 2.9 + 0.8 < CD, "48T would touch the X axle spacer"
    assert ra45 + D_SHAFT / 2 + 0.8 < CD, "45T would touch the output shaft"
    d_mx = float(np.linalg.norm(P_M - P_X))
    assert d_mx > ra45 + 1.0 + 0.8, "45T would hit the motor shaft tip"
    assert top - MOTOR_SHAFT_REACH > L2[0] or d_mx > ra45 + 1.8

    # ---- housing outline
    from shapely.geometry import LineString, Point
    from shapely.ops import unary_union

    sleeve_r = (MOTOR_DIA + MOTOR_FIT) / 2 + SLEEVE_WALL
    env = [(P_Y, ra48 + CAVITY_MARGIN), (P_X, ra45 + CAVITY_MARGIN), (P_M, sleeve_r - WALL + 0.5)]
    cavity2d = unary_union([Point(*p).buffer(r, 128) for p, r in env]).convex_hull
    outer2d = cavity2d.buffer(WALL, 64)

    def prism(poly, z0, z1):
        face = bd.Polygon(*list(poly.exterior.coords)[:-1], align=None)
        return bd.extrude(face, amount=z1 - z0, dir=(0, 0, 1)).moved(bd.Location((0, 0, z0)))

    cen = np.array(cavity2d.centroid.coords[0])
    lugs = []
    for deg in (0, 90, -90, 180):
        d = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
        hit = LineString([cen, cen + d * 200]).intersection(outer2d.exterior)
        hp = np.array(hit.coords[0]) if hit.geom_type == "Point" else np.array(hit.geoms[0].coords[0])
        lugs.append(hp + d * 2.3)

    def many(points, r, z0, z1):
        s = None
        for p in points:
            c = at(cyl(r, z0, z1), p)
            s = c if s is None else s + c
        return s

    # tray
    tray = prism(outer2d, 0, LID_Z) + many(lugs, 4.2, 0, LID_Z)
    tray = tray - prism(cavity2d, FLOOR, LID_Z + 1)
    tray = tray + at(cyl(2.9, FLOOR, L3[0] - 0.2), P_X) + at(cyl(4.0, FLOOR, L3[0] - 0.2), P_Y)  # thrust washers
    tray = tray - many(lugs + [P_X], SCREW_CLEAR / 2, -1, 40) - at(cyl(SHAFT_JOURNAL / 2, -1, 40), P_Y)
    parts["housing_tray"] = tray

    # lid with motor sleeve
    lid = prism(outer2d, LID_Z, top) + many(lugs, 4.2, LID_Z, top)

    def stadium(dia, flats, z0, h):
        c = cyl(dia / 2, z0, z0 + h)
        b = bd.Box(dia + 2, flats, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
        return c & b.moved(bd.Location((0, 0, z0)))

    w_in, f_in = MOTOR_DIA + MOTOR_FIT, MOTOR_FLATS + MOTOR_FIT
    sleeve = stadium(w_in + 2 * SLEEVE_WALL, f_in + 2 * SLEEVE_WALL, top, SLEEVE_LEN)
    sleeve = sleeve - stadium(w_in, f_in, top - 1, SLEEVE_LEN + 2)
    slot = bd.Box(30, 4, SLEEVE_LEN - 4, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN))
    sleeve = sleeve - slot.rotate(bd.Axis.Z, ang(P_Y, P_M)).moved(bd.Location((0, 0, top + 4)))
    lid = lid + at(sleeve, P_M)
    lid = lid - many(lugs + [P_X], SCREW_CLEAR / 2, -1, 60) - at(cyl(SHAFT_JOURNAL / 2, -1, 60), P_Y)
    lid = lid - at(cyl(MOTOR_BOSS_HOLE / 2, -1, 60), P_M)
    parts["housing_lid"] = lid
    return parts


def print_pose(name, shape):
    if name in ("compound_y_48_15", "compound_x_45_12"):
        shape = shape.rotate(bd.Axis.X, 180)  # big gear on the bed
    elif name == "output_shaft":
        shape = shape.rotate(bd.Axis.X, 90)  # lie on a flat
    bb = shape.bounding_box()
    return shape.moved(bd.Location((-bb.center().X, -bb.center().Y, -bb.min.Z)))


def check(parts):
    names, worst = list(parts), 0.0
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if parts[a].bounding_box().overlaps(parts[b].bounding_box()):
                v = (parts[a] & parts[b]).volume
                worst = max(worst, v)
                if v > 1e-3:
                    print(f"  INTERFERENCE {a} x {b}: {v:.3f} mm^3")
    return worst


def main():
    out = Path(__file__).parent / "out_compact"
    out.mkdir(parents=True, exist_ok=True)
    parts = build()
    for n, s in parts.items():
        assert s.is_valid and len(s.solids()) == 1, f"{n}: {len(s.solids())} solids"
    worst = check(parts)
    print(f"interference check: worst overlap {worst:.4f} mm^3")
    assert worst < 1e-3, "parts collide"
    box = parts["housing_tray"].bounding_box()
    full = (parts["housing_tray"] + parts["housing_lid"]).bounding_box()
    print(f"housing: {box.size.X:.1f} x {box.size.Y:.1f} x {LID_Z + LID:.1f} mm "
          f"(with motor sleeve {full.size.Z:.1f} mm tall)")
    print("ratio: (48/12) * (45/15) * (48/12) = %.0f : 1" % (48 / 12 * 45 / 15 * 48 / 12))

    asm = []
    for n, s in parts.items():
        s.label = n
        s.color = bd.Color("#f2c230" if n.startswith("housing") else "#ffffff")
        asm.append(s)
        bd.export_stl(print_pose(n, s), str(out / f"{n}.stl"), tolerance=0.01, angular_tolerance=0.1)
    bd.export_step(bd.Compound(children=asm, label="bo_gearbox_compact"),
                   str(out / "bo_gearbox_compact_assembly.step"))
    print(f"wrote {len(parts)} print-ready STLs + assembly STEP to {out}")


if __name__ == "__main__":
    main()
