# BO / TT-style gear motor gearboxes, fully 3D-printable, 1:48

Two versions for a standard **130-size DC motor** (the motor inside yellow BO/TT robot
motors). **The motor is the only thing you buy.** Every other part is printed, including
the round pins the gears turn on and the pins that hold the lid on. No screws, nuts or glue.
Both have a double-D output shaft that fits standard BO/TT wheels (5.4 mm round, 3.7 mm
across the flats).

| | Compact (recommended) | Large |
| --- | --- | --- |
| Housing | **77 × 66 × 19 mm** (+16 mm motor sleeve) | 107 × 94 × 22 mm (+16 mm sleeve) |
| Gear teeth | Module 0.8 | Module 1.0 (coarser, most forgiving) |
| Layout | Gears stacked on 2 axles, as in a real TT motor | 4 separate axles |
| Output shaft | Under the floor, away from the motor | Both sides |
| Parts | 13 (5 of them pins) | 14 (6 of them pins) |
| **Print everything** | `out_compact/bo_gearbox_compact_ALL_PARTS.3mf` (164 × 138 mm plate) | `out/bo_gearbox_ALL_PARTS.3mf` (215 × 194 mm plate) |
| Open in CAD | `out_compact/bo_gearbox_compact_assembly.step` | `out/bo_gearbox_assembly.step` |
| Source (one file) | `bo_gearbox_compact.py` | `bo_gearbox.py` |

Each `ALL_PARTS.3mf` holds every part on one plate, each already lying in its print
orientation. Open it in Cura, PrusaSlicer, Bambu Studio or OrcaSlicer and print. Both
plates fit a 220 × 220 mm bed. The `.stl` files in the same folders are the same parts
one by one.

## How the printed pins work

- **Gear axles:** round 4.0 mm pins. The gears have 4.5 mm bores, so they turn freely
  on the pin.
- **Lid pins:** the same 4.0 mm pins, pushed through the 4 lugs (tray and lid together)
  to hold the box closed.
- The holes in the tray and lid are 4.1 mm. Printed holes come out a little smaller, so
  the pins press in snugly. If a pin is too tight, run a 4 mm drill through the hole by
  hand. If it's too loose, set `PIN_HOLE` to 4.0 at the top of the script and reprint
  the tray and lid.
- The pins print lying down, which makes them strong. A 0.3 mm flat along one side sits
  on the bed; the rest is round.

---

## Compact version

![compact print plate](compact_print_plate.png)
![compact exploded](compact_exploded_preview.png)

Ratio 48 : 1 = (48/12) × (45/15) × (48/12). Every mesh has the same 24 mm centre
distance, so all gears sit on two axles. The middle compound gear spins freely on the
output shaft, as in a TT gearbox. About 47 g PLA if printed solid.

| Part | Qty | Note |
| --- | --- | --- |
| `housing_tray` | 1 | Floor down, no supports |
| `housing_lid` | 1 | Flat face down, motor sleeve up |
| `motor_pinion` | 1 | 12T, presses onto the 2 mm motor shaft |
| `compound_y_48_15` | 1 | 48T + 15T, spins on the output shaft |
| `compound_x_45_12` | 1 | 45T + 12T, spins on the axle pin |
| `output_gear_48` | 1 | 48T, snug on the D-shaft |
| `output_shaft` | 1 | Double-D, for the wheel |
| `axle_spacer` | 1 | Small tube above compound X |
| `pin_axle_x` | 1 | Axle for compound X |
| `pin_lug_1…4` | 4 | Hold the lid on |

**Assembly:**
1. Push the **output shaft** through the **output gear** and down into the big hole in
   the tray floor, so 9 mm sticks out underneath.
2. Slide **compound Y** over the shaft, 15T down, so it sits on the output gear.
3. Press **pin_axle_x** into the floor hole next to the shaft. Slide **compound X** onto
   it, 12T down, so it meshes with the output gear and the 15T, then the **axle spacer**.
4. Press the **motor pinion** onto the motor shaft, flush with its tip.
5. Put the **lid** on so the axle pin and the output shaft come through their holes.
   Slide the motor into the sleeve: its front bushing goes into the lid hole.
6. Press the **4 lug pins** through the lugs, flush top and bottom. Turn the shaft by
   hand: it should turn freely.

**Print:** 0.4 mm nozzle, **0.12 mm layers for the gears** (module 0.8 teeth are small),
4 walls, 40 % infill on gears and pins, PLA or PETG. Turn on elephant-foot compensation.

---

## Large version

![large print plate](print_plate.png)
![exploded](exploded_preview.png)

| | |
| --- | --- |
| Ratio | 48 : 1 = (36/12) × (48/12) × (48/12) |
| Output speed | ≈ 130–250 rpm no load at 3–6 V (depends on the motor) |
| Gears | Module 1.0, 20° involute, 12T pinions with +0.3 profile shift (no undercut) |
| Housing | 106.6 × 94.4 × 21.8 mm, plus a 16 mm motor sleeve on the lid |
| Plastic | About 85 g PLA if printed solid |

| Part | Qty | Note |
| --- | --- | --- |
| `housing_tray` | 1 | Floor down, no supports |
| `housing_lid` | 1 | Flat face down, motor sleeve up |
| `motor_pinion` | 1 | 12T, presses onto the 2 mm motor shaft |
| `compound_a_36_12` | 1 | 36T + 12T |
| `compound_b_48_12` | 1 | 48T + 12T |
| `output_gear_48` | 1 | 48T with hub, snug on the D-shaft |
| `output_shaft` | 1 | Double-D, comes out both sides |
| `axle_spacer` | 1 | Small tube above compound B |
| `pin_axle_a`, `pin_axle_b` | 2 | Axles for compound A and B |
| `pin_lug_1…4` | 4 | Hold the lid on |

**Assembly:**
1. Push the **output shaft** through the **output gear** (hub up) and drop it into the
   big hole in the tray floor.
2. Press **pin_axle_a** into the hole through the small floor pillar. Slide
   **compound A** on, small gear down, so it rests on the pillar.
3. Press **pin_axle_b** into the remaining floor hole. Slide **compound B** on, small
   gear down, so it meshes with the output gear, then the **axle spacer**.
4. Press the **motor pinion** onto the motor shaft, flush with its tip.
5. Put the **lid** on so both axle pins and the output shaft come through their holes,
   then slide the motor into the sleeve. The pinion meshes with compound A's 36T.
6. Press the **4 lug pins** through the lugs. Turn the output by hand: it should turn
   freely.

**Print:** PLA or PETG, 0.4 mm nozzle, 0.12–0.16 mm layers for the gears (0.2 mm is fine
for tray and lid), 4 walls on gears, shaft and pins, 30–50 % infill on gears, 20 % on the
housing. Turn on elephant-foot compensation so gears don't bind.

---

## Change either version

Each version is one self-contained Python file that rebuilds all its files
(`pip install build123d numpy shapely`, then `python gearbox/bo_gearbox_compact.py` or
`python gearbox/bo_gearbox.py`, about 5 minutes). The fits are at the top of the file:
`PIN_HOLE`, `AXLE_HOLE`, `D_FIT`, `MOTOR_FIT` and `BACKLASH`. Before writing any files,
each script checks that every part is one valid solid, that no two parts overlap in the
assembled gearbox, and that nothing overlaps on the print plate.
