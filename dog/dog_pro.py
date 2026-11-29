"""Professional 3D-printable dog figurine (Labrador-style, standing on an oval plinth).

The dog is sculpted as a signed-distance field (SDF): anatomical primitives (ellipsoids
and tapered capsules for chest, ribcage, loin, croup, shoulders, angulated legs, skull,
muzzle, drop ears, tail) are blended with smooth unions so every joint flows like a
hand-sculpted figure, with fine detail: eyelids, lips, sculpted toes, and nostrils
carved by smooth subtraction. The field is meshed with marching cubes into one
watertight, manifold body.

Units: millimetres, +Z up, the dog faces +X. The plinth's underside is z = PLINTH_BOTTOM
(or, with --no-base, the paws are cut flat at z = 0).

    pip install numpy scikit-image trimesh fast-simplification build123d
    python dog/dog_pro.py                 # -> dog/out_pro/dog_pro.stl, .3mf, .step
    python dog/dog_pro.py --no-base       # paws flat on the bed, no plinth
    python dog/dog_pro.py --scale 0.75    # smaller print
"""

import argparse
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------------------
# SDF primitives (vectorised over an (N, 3) array of points)
# ---------------------------------------------------------------------------


def rot_matrix(rx=0.0, ry=0.0, rz=0.0):
    rx, ry, rz = np.radians([rx, ry, rz])
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    X = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Z = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Z @ Y @ X


def sphere(c, r):
    c = np.asarray(c, float)
    return lambda p: np.linalg.norm(p - c, axis=1) - r


def ellipsoid(c, radii, rot=(0, 0, 0)):
    """Ellipsoid (bound-corrected approximation, accurate near the surface)."""
    c, radii = np.asarray(c, float), np.asarray(radii, float)
    R = rot_matrix(*rot)

    def f(p):
        q = (p - c) @ R  # world -> local
        k0 = np.linalg.norm(q / radii, axis=1)
        k1 = np.linalg.norm(q / radii**2, axis=1)
        return k0 * (k0 - 1.0) / np.maximum(k1, 1e-9)

    return f


def cone(a, b, ra, rb):
    """Capsule from a (radius ra) to b (radius rb) - a 'round cone' limb segment."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    ba = b - a
    l2 = ba @ ba
    rr = ra - rb
    a2 = l2 - rr * rr
    il2 = 1.0 / l2

    def f(p):
        pa = p - a
        y = pa @ ba
        z = y - l2
        x = pa * l2 - y[:, None] * ba
        x2 = np.einsum("ij,ij->i", x, x)
        y2 = y * y * l2
        z2 = z * z * l2
        k = np.sign(rr) * rr * rr * x2
        d = np.where(
            np.sign(z) * a2 * z2 > k,
            np.sqrt(x2 + z2) * il2 - rb,
            np.where(
                np.sign(y) * a2 * y2 < k,
                np.sqrt(x2 + y2) * il2 - ra,
                (np.sqrt(x2 * a2 * il2) + y * rr) * il2 - ra,
            ),
        )
        return d

    return f


def torus(c, axis, R, r):
    c = np.asarray(c, float)
    n = np.asarray(axis, float)
    n = n / np.linalg.norm(n)

    def f(p):
        q = p - c
        h = q @ n
        radial = np.linalg.norm(q - h[:, None] * n, axis=1)
        return np.sqrt((radial - R) ** 2 + h**2) - r

    return f


def oval_plinth(cx, a, b, z0, z1, edge):
    """Elliptic slab with rounded edges: semi-axes a, b; spans z0..z1."""

    def f(p):
        x, y, z = p[:, 0] - cx, p[:, 1], p[:, 2]
        k = np.sqrt((x / (a - edge)) ** 2 + (y / (b - edge)) ** 2)
        d2 = (k - 1.0) * min(a - edge, b - edge)  # approx 2D distance to inset ellipse
        dz = np.abs(z - (z0 + z1) / 2) - ((z1 - z0) / 2 - edge)
        out = np.sqrt(np.maximum(d2, 0) ** 2 + np.maximum(dz, 0) ** 2)
        return out + np.minimum(np.maximum(d2, dz), 0) - edge

    return f


def smin(a, b, k):
    h = np.clip(0.5 + 0.5 * (b - a) / k, 0, 1)
    return b * (1 - h) + a * h - k * h * (1 - h)


def smax_sub(a, b, k):
    """Smooth subtraction: a minus b."""
    h = np.clip(0.5 - 0.5 * (a + b) / k, 0, 1)
    return a * (1 - h) + (-b) * h + k * h * (1 - h)


# ---------------------------------------------------------------------------
# The dog
# ---------------------------------------------------------------------------

PLINTH_BOTTOM = -7.0


def build_dog(with_base=True):
    """Return list of (operation, sdf, k) applied in order."""
    ops = []
    U = lambda f, k: ops.append(("u", f, k))  # noqa: E731
    S = lambda f, k: ops.append(("s", f, k))  # noqa: E731

    # --- torso: chest, ribcage, loin (tucked belly), croup, withers
    U(ellipsoid((27, 0, 61), (21, 14.5, 20)), 0)
    U(ellipsoid((8, 0, 64), (25, 15, 18), rot=(0, 4, 0)), 8)
    U(ellipsoid((-15, 0, 67.5), (20, 12.5, 12.5)), 8)
    U(ellipsoid((-34, 0, 67), (16, 13.5, 15)), 8)
    U(ellipsoid((22, 0, 74), (18, 11, 8)), 6)  # withers / topline
    for s in (-1, 1):
        U(ellipsoid((25, s * 8.5, 66), (11, 6, 14), rot=(0, -25, 0)), 5)  # shoulder blade

    # --- neck (arched, thicker at the shoulders)
    U(cone((30, 0, 70), (49, 0, 95), 13.5, 9.5), 7)

    # --- head: skull, cheeks, stop/brow, muzzle, lower jaw, nose
    U(ellipsoid((54, 0, 103), (14, 11, 11.5), rot=(0, -8, 0)), 5)
    for s in (-1, 1):
        U(ellipsoid((60, s * 4.5, 97.5), (9, 7.5, 7.5)), 3)  # cheeks
        U(ellipsoid((64, s * 4.8, 106.5), (5, 4.5, 3.2)), 3)  # brow ridges
    U(cone((62, 0, 100.5), (75.5, 0, 98.4), 8, 6.0), 4)  # upper muzzle
    U(cone((62, 0, 94), (73.5, 0, 93.6), 6.0, 4.0), 3)  # lower jaw
    U(ellipsoid((79.2, 0, 100.4), (3.0, 4.7, 3.5), rot=(0, -18, 0)), 1.2)  # nose leather

    # eyes: domed eyeballs set under the brow, a tight blend leaves a crisp eyelid crease
    for s in (-1, 1):
        U(sphere((64.6, s * 8.4, 103.0), 2.4), 0.3)
        U(ellipsoid((64.3, s * 8.5, 105.0), (2.8, 1.8, 1.0), rot=(s * 20, 0, 0)), 0.8)  # upper lid
    # nostrils
    for s in (-1, 1):
        S(ellipsoid((82.4, s * 1.9, 100.0), (1.2, 1.0, 0.9), rot=(0, 0, s * 25)), 0.4)
    # philtrum: the groove from the nose down to the lip
    S(cone((82.6, 0, 99.6), (79.0, 0, 95.6), 0.5, 0.45), 0.35)
    # upper lips (flews) hang over the lower jaw; the tight blend leaves a natural mouth line
    for s in (-1, 1):
        U(ellipsoid((70.0, s * 4.6, 94.8), (8.0, 2.7, 3.8), rot=(0, 6, s * -14)), 0.4)

    # --- drop ears: a folded root on the skull, then a teardrop flap lying against the cheek
    for s in (-1, 1):
        U(ellipsoid((51.5, s * 10.3, 107.0), (5.0, 2.4, 3.0), rot=(s * 30, 0, 0)), 3.0)
        U(ellipsoid((51.0, s * 11.6, 99.0), (6.4, 2.1, 10.5), rot=(s * 7, -10, 0)), 1.6)
        U(ellipsoid((50.0, s * 11.9, 92.0), (5.0, 2.0, 4.5), rot=(s * 7, -10, 0)), 1.6)

    # --- collar
    U(torus((37.5, 0, 81), (19, 0, 25), 11.6, 1.5), 0.8)

    # --- front legs: upper arm, forearm, pastern, paw
    for s in (-1, 1):
        y = s * 8.5
        U(cone((27, y, 60), (21, y * 1.05, 44), 9, 6.3), 5)
        U(cone((21, y * 1.05, 44), (23, y, 12), 5.6, 4.2), 2.5)
        U(cone((23, y, 12), (26, y, 4.5), 4.2, 4.4), 1.5)
        U(ellipsoid((28.5, y, 3.8), (7.8, 6, 4.3)), 2)
    # --- hind legs: thigh, gaskin (angled stifle), hock, metatarsus, paw
    for s in (-1, 1):
        y = s * 9
        U(ellipsoid((-35, y, 57), (13, 6.0, 16), rot=(0, 22, 0)), 8)
        U(cone((-36, y, 62), (-27, y, 40), 10, 6.8), 4)
        U(cone((-27, y, 40), (-44, y * 0.95, 20), 6.3, 4.3), 2.5)
        U(cone((-44, y * 0.95, 20), (-41, y, 4.5), 4.2, 4.4), 1.5)
        U(ellipsoid((-38, y, 3.8), (7.8, 6, 4.3)), 2)

    # four sculpted toes on the front of every paw (a tight blend leaves a crease between them)
    for px, py in ((28.5, 8.5), (28.5, -8.5), (-38, 9), (-38, -9)):
        for dy, dx in ((-3.7, -1.0), (-1.25, 0.0), (1.25, 0.0), (3.7, -1.0)):
            U(ellipsoid((px + 5.0 + dx, py + dy, 2.9), (3.0, 1.75, 2.9)), 0.5)

    # --- tail: otter-style, carried up and back (self-supporting when printed)
    U(cone((-46, 0, 72), (-57, 0, 79), 5.6, 4.4), 3)
    U(cone((-57, 0, 79), (-63, 0, 89), 4.4, 3.3), 1)
    U(cone((-63, 0, 89), (-64, 0, 97.5), 3.3, 2.3), 1)

    # --- oval plinth
    if with_base:
        U(oval_plinth(-5, 68, 29, PLINTH_BOTTOM, 0.4, 2.0), 2.5)

    return ops


def evaluate(ops, pts):
    d = None
    for op, f, k in ops:
        v = f(pts)
        if d is None:
            d = v
        elif op == "u":
            d = np.minimum(d, v) if k == 0 else smin(d, v, k)
        else:
            d = smax_sub(d, v, k)
    return d


def mesh_dog(with_base=True, res=0.35):
    from skimage import measure

    ops = build_dog(with_base)
    lo = np.array([-78.0, -33.0, (PLINTH_BOTTOM - 2) if with_base else -2.0])
    hi = np.array([88.0, 33.0, 124.0])
    n = np.ceil((hi - lo) / res).astype(int) + 1
    xs, ys, zs = (np.linspace(lo[i], lo[i] + (n[i] - 1) * res, n[i]) for i in range(3))
    vol = np.empty(n, dtype=np.float32)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    for k, z in enumerate(zs):  # slice by slice keeps memory small
        pts = np.column_stack([X.ravel(), Y.ravel(), np.full(X.size, z)])
        d = evaluate(ops, pts)
        if not with_base:
            d = np.maximum(d, -z)  # cut paws flat at z = 0
        vol[:, :, k] = d.reshape(X.shape)
    # pad so the surface is always closed
    vol = np.pad(vol, 1, constant_values=10.0)
    verts, faces, _, _ = measure.marching_cubes(vol, 0.0, spacing=(res, res, res))
    verts += lo - res
    return verts, faces[:, ::-1]


def main():
    import trimesh

    ap = argparse.ArgumentParser()
    ap.add_argument("--no-base", action="store_true")
    ap.add_argument("--scale", type=float, default=1.0)
    ap.add_argument("--res", type=float, default=0.35, help="voxel size in mm (smaller = finer)")
    ap.add_argument("--faces", type=int, default=250_000, help="triangle budget for STL/3MF")
    ap.add_argument("--step-faces", type=int, default=12_000, help="triangle budget for STEP (faceted, ~2.5 kB per triangle)")
    ap.add_argument("--no-step", action="store_true")
    ap.add_argument("--out", default=str(Path(__file__).parent / "out_pro"))
    args = ap.parse_args()

    v, f = mesh_dog(not args.no_base, args.res)
    mesh = trimesh.Trimesh(v, f, process=True)
    mesh.update_faces(mesh.nondegenerate_faces())  # zero-area marching-cubes slivers
    mesh.remove_unreferenced_vertices()
    print(f"marching cubes: {len(mesh.faces)} faces")

    import fast_simplification

    def decimate(m, target):
        if len(m.faces) <= target:
            return m
        vv, ff = fast_simplification.simplify(m.vertices, m.faces, 1 - target / len(m.faces))
        out = trimesh.Trimesh(vv, ff, process=True)
        trimesh.repair.fix_normals(out)
        return out

    mesh = decimate(mesh, args.faces)
    trimesh.repair.fix_normals(mesh)
    if args.scale != 1.0:
        mesh.apply_scale(args.scale)

    bodies = mesh.split(only_watertight=False)
    genus = (2 - mesh.euler_number) // 2
    print(f"bodies: {len(bodies)}  watertight: {mesh.is_watertight}  "
          f"winding ok: {mesh.is_winding_consistent}  genus: {genus}")
    assert len(bodies) == 1 and mesh.is_watertight, "mesh must be one watertight body"
    # four legs joining body and plinth make exactly 3 loops; anything more is a stray gap
    assert genus == (0 if args.no_base else 3), f"unexpected tunnels in the mesh (genus {genus})"
    ext = mesh.extents
    print(f"size  : {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm")
    print(f"volume: {mesh.volume / 1000:.1f} cm^3  (~{mesh.volume / 1000 * 1.24:.0f} g PLA solid)")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    name = "dog_pro" if not args.no_base else "dog_pro_nobase"
    mesh.export(out / f"{name}.stl")
    mesh.export(out / f"{name}.3mf")
    print(f"wrote {out / name}.stl, .3mf  ({len(mesh.faces)} faces)")

    if not args.no_step:
        write_step(decimate(mesh, args.step_faces), out / f"{name}.step")


def write_step(mesh, path):
    """Faceted STEP: each triangle becomes a planar face, sewn into one closed solid."""
    import build123d as bd
    from OCP.BRepBuilderAPI import (
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakePolygon,
        BRepBuilderAPI_MakeSolid,
        BRepBuilderAPI_Sewing,
    )
    from OCP.gp import gp_Pnt
    from OCP.ShapeFix import ShapeFix_Solid
    from OCP.TopoDS import TopoDS

    sew = BRepBuilderAPI_Sewing(1e-4)
    P = [gp_Pnt(*map(float, v)) for v in mesh.vertices]
    for a, b, c in mesh.faces:
        poly = BRepBuilderAPI_MakePolygon(P[a], P[b], P[c], True)
        sew.Add(BRepBuilderAPI_MakeFace(poly.Wire(), True).Face())
    sew.Perform()
    shell = TopoDS.Shell(sew.SewedShape())
    solid = BRepBuilderAPI_MakeSolid(shell).Solid()
    fix = ShapeFix_Solid(solid)
    fix.Perform()
    s = bd.Solid(fix.Solid())
    print(f"STEP solid valid: {s.is_valid}  volume: {s.volume / 1000:.1f} cm^3  faces: {len(mesh.faces)}")
    bd.export_step(s, str(path))
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
