# Dog figurines — 3D-printable

Two designs live here. **`dog_pro` is the one to print**; `dog` was the first quick version.

## 1. `dog_pro` — sculpted Labrador on an oval plinth (recommended)

![dog_pro](dog_pro_preview.png)
![dog_pro head](dog_pro_head.png)

A realistic standing Labrador-style dog, sculpted with smooth anatomical blends: deep
chest, tucked belly, shoulder blades, angulated hind legs (stifle and hock), four
sculpted toes per paw, drop ears with a folded root, eyelids, lips (flews), a nose with
nostrils and a philtrum, a collar and an otter tail. It stands on a rounded oval plinth
so all four legs are anchored for printing and display.

| | |
| --- | --- |
| Size | 158 × 58 × 122 mm (L × W × H), plinth included |
| Volume | 171.6 cm³ (≈ 213 g PLA solid; ≈ 85 g at 15 % infill with 3 walls) |
| Mesh | One watertight, manifold body, 250 k triangles |
| Files | `out_pro/dog_pro.stl`, `out_pro/dog_pro.3mf` (print), `out_pro/dog_pro.step` (CAD) |

The STEP is a faceted solid (12 k planar triangles sewn into one valid closed solid),
as is usual for sculpted organic shapes. It imports into Fusion 360, SolidWorks,
FreeCAD and Onshape for placement, booleans or engraving the plinth; print from the
STL/3MF, which carry the full detail.

### Rebuild / options

```bash
pip install numpy scikit-image trimesh fast-simplification build123d
python dog/dog_pro.py                 # ~5 min: STL, 3MF and STEP into dog/out_pro/
python dog/dog_pro.py --no-base       # without the plinth, paws flat on the bed
python dog/dog_pro.py --scale 0.7     # smaller print (~110 mm long)
python dog/dog_pro.py --res 0.25      # finer surface (slower)
```

Every body part is one line in `build_dog()` (a centre, radii and a blend amount), so
proportions are easy to adjust.

### Print settings (FDM, PLA)

- Orientation: as exported, plinth flat on the bed.
- **Supports: tree/organic, on.** The belly, chin, lips and ears overhang. The tail
  rises and prints without support.
- 0.12 mm layers for the face; 0.16–0.2 mm is fine for a quicker print.
- 3 walls, 10–15 % gyroid infill. No brim needed: the plinth holds it down.
- Resin (SLA/MSLA): hollow to 2 mm walls with drain holes under the plinth, tilt 15–30°.
- Keep `--scale` ≥ 0.6 so legs and tail stay ≥ 5 mm thick.

## 2. `dog` — first simple version

![dog](dog_preview.png)

Built from CAD primitives in build123d (`dog.py`). 120 × 34 × 92 mm, no plinth, files in
`out/` (`dog.stl`, `dog.3mf`, `dog.step`). Print standing on its paws with tree supports
and a 5 mm brim.
