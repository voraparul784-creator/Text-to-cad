"""3D-printable standing dog figurine, modelled in build123d.

Units: millimetres, +Z up, the dog faces +X. All four paws are cut flat at z=0
so the model sits on the print bed. Every feature is fused into one watertight
solid, so it slices as a single body.

Run:  python dog/dog.py            -> writes dog/out/dog.step, dog.stl, dog.3mf
      python dog/dog.py --scale 1.5 -> same model, 1.5x larger
"""

import argparse
from pathlib import Path

import build123d as bd

# ---- Tunable dimensions (mm) -------------------------------------------------
LEG_RADIUS = 6.0  # keep >= 4 mm so legs survive printing at small scale
BODY_HEIGHT = 45.0  # height of the body centre above the bed


def ellipsoid(center, radii, rot=(0, 0, 0)):
    """Ellipsoid with semi-axes `radii`, rotated (deg about X, Y, Z) then moved to `center`."""
    s = bd.scale(bd.Sphere(1), radii)
    s = s.rotate(bd.Axis.X, rot[0]).rotate(bd.Axis.Y, rot[1]).rotate(bd.Axis.Z, rot[2])
    return s.moved(bd.Location(center))


def rod(p0, p1, r):
    """Cylinder of radius r from point p0 to p1, with rounded (spherical) ends."""
    p0, p1 = bd.Vector(*p0), bd.Vector(*p1)
    d = p1 - p0
    cyl = bd.Cylinder(r, d.length, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    cyl = cyl.moved(bd.Location(bd.Plane(origin=p0, z_dir=d)))
    return cyl + bd.Sphere(r).moved(bd.Location(p0)) + bd.Sphere(r).moved(bd.Location(p1))


def dog_body():
    z = BODY_HEIGHT
    parts = []

    # Torso: main barrel, deep chest, rounded rump
    parts.append(ellipsoid((0, 0, z), (34, 15, 15)))
    parts.append(ellipsoid((20, 0, z + 1), (16, 15, 18)))
    parts.append(ellipsoid((-22, 0, z + 1), (15, 14.5, 15)))

    # Legs (front pair straight, back pair with a thigh bulge) and paws
    for y in (-8.5, 8.5):
        # front leg
        parts.append(rod((22, y, 3), (21, y, z), LEG_RADIUS))
        parts.append(ellipsoid((25, y, 2.5), (9, 6.5, 5)))
        # back leg: thigh + lower leg angled slightly back
        parts.append(ellipsoid((-23, y * 1.05, z - 6), (11, 6.5, 15), rot=(0, 15, 0)))
        parts.append(rod((-24, y, 3), (-27, y, z - 12), LEG_RADIUS))
        parts.append(ellipsoid((-21, y, 2.5), (9, 6.5, 5)))

    # Neck rising forward, head, snout, nose
    parts.append(rod((24, 0, z + 6), (36, 0, z + 28), 10.5))
    parts.append(bd.Sphere(14).moved(bd.Location((40, 0, z + 33))))
    parts.append(ellipsoid((52, 0, z + 28), (12, 8.5, 7.5)))
    parts.append(bd.Sphere(3.8).moved(bd.Location((63.5, 0, z + 30))))

    # Brow bumps and eyes (raised so they print as visible detail)
    for y in (-6.5, 6.5):
        parts.append(ellipsoid((49, y, z + 37), (4, 4, 3)))
        parts.append(bd.Sphere(2.2).moved(bd.Location((51.5, y, z + 36))))

    # Floppy ears hanging down the sides of the head
    for y, tilt in ((-12.5, -18), (12.5, 18)):
        parts.append(ellipsoid((38, y, z + 29), (7, 3, 12), rot=(tilt, -10, 0)))

    # Tail: swept tube curving up from the rump, with a rounded tip
    tail_path = bd.Spline((-34, 0, z + 4), (-44, 0, z + 12), (-49, 0, z + 26), (-47, 0, z + 34))
    start_dir = tail_path.tangent_at(0)
    profile = bd.Circle(4.2).moved(bd.Location(bd.Plane(origin=tail_path @ 0, z_dir=start_dir)))
    tail = bd.sweep(profile, path=tail_path)
    parts.append(tail.solids()[0])
    parts.append(bd.Sphere(4.2).moved(bd.Location(tail_path @ 1)))

    # Collar ring around the neck
    collar = bd.Torus(11.2, 2.0).moved(
        bd.Location(bd.Plane(origin=(29, 0, z + 15), z_dir=(12, 0, 22)))
    )
    parts.append(collar)

    dog = parts[0]
    for p in parts[1:]:
        dog = dog + p

    # Flat bottom: cut everything below the bed
    bed = bd.Box(400, 400, 100, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MAX))
    dog = dog - bed
    return dog


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--out", default=str(Path(__file__).parent / "out"))
    args = ap.parse_args()

    dog = dog_body()
    if args.scale != 1.0:
        dog = bd.scale(dog, args.scale)
    solids = dog.solids()
    assert len(solids) == 1, f"expected one fused solid, got {len(solids)}"
    dog = solids[0]
    assert dog.is_valid, "solid is not valid"

    bb = dog.bounding_box()
    print(f"solids: {len(solids)}  valid: {dog.is_valid}")
    print(f"size  : {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
    print(f"volume: {dog.volume / 1000:.1f} cm^3  (~{dog.volume / 1000 * 1.24:.0f} g PLA solid)")
    assert abs(bb.min.Z) < 1e-6, "bottom must sit on z=0"

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    bd.export_step(dog, str(out / "dog.step"))
    for ext in ("stl", "3mf"):
        m = bd.Mesher()
        m.add_shape(dog, linear_deflection=0.02, angular_deflection=0.1)
        m.write(str(out / f"dog.{ext}"))
    print(f"wrote {out}/dog.step, dog.stl, dog.3mf")


if __name__ == "__main__":
    main()
