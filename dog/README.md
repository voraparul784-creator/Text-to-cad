# Dog figurine — 3D-printable

A stylised standing dog (floppy ears, collar, curled-up tail), modelled as code in
[build123d](https://github.com/gumyr/build123d), the CAD library text-to-cad uses.

![preview](dog_preview.png)

| | |
| --- | --- |
| Size | 120.5 × 34.4 × 92.0 mm (L × W × H) |
| Volume | 83.9 cm³ (≈ 104 g PLA if solid; ≈ 25–35 g at 15 % infill) |
| Geometry | One fused, valid solid; STL/3MF are watertight, single body |
| Files | `out/dog.step` (CAD), `out/dog.stl`, `out/dog.3mf` (slicer) |

## Rebuild / resize

```bash
pip install build123d
python dog/dog.py               # writes dog/out/dog.step, .stl, .3mf
python dog/dog.py --scale 0.6   # smaller dog (~72 mm long)
```

`LEG_RADIUS` and `BODY_HEIGHT` at the top of `dog.py` are the main knobs; each feature
(ears, tail, snout, collar) is one line in `dog_body()`.

## Print settings (FDM, PLA)

- Orientation: as exported — standing on its four paws (flat at z = 0).
- **Supports: on, tree/organic, "touching build plate" is not enough** — the belly,
  chin, ears and snout overhang. Tree supports peel off cleanly from the rounded shapes.
- 0.12–0.16 mm layers for the face detail; 3 walls; 10–15 % gyroid infill.
- A brim (5 mm) helps the four small paw footprints stay down on tall prints.
- Below ~0.6× scale the tail and legs get thin; keep `LEG_RADIUS` ≥ 4 mm after scaling.
