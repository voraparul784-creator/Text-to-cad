# BO / TT-style gear motor gearboxes, fully 3D-printable, 1:48

Two versions for a standard **130-size DC motor** (the motor inside yellow BO/TT robot
motors). Both have a double-D output shaft that fits standard BO/TT wheels (5.4 mm round,
3.7 mm across the flats).

| | Compact (recommended) | Large |
| --- | --- | --- |
| Housing | **77 × 66 × 19 mm** (+16 mm motor sleeve) | 107 × 94 × 22 mm (+16 mm sleeve) |
| Gear teeth | Module 0.8 | Module 1.0 (coarser, most forgiving) |
| Layout | Gears stacked on 2 axles, as in a real TT motor | 4 separate axles |
| Output shaft | Under the floor, away from the motor | Both sides |
| Files | `out_compact/`, script `bo_gearbox_compact.py` | `out/`, script `bo_gearbox.py` |

## ⭐ One file for everything (compact version; the large one is below)

| Want to... | Open this one file |
| --- | --- |
| **Print it** | `out_compact/bo_gearbox_compact_ALL_PARTS.3mf`: all 8 parts on one 173 × 138 mm plate, each already lying in its print orientation (Cura, PrusaSlicer, Bambu Studio, OrcaSlicer) |
| **Open it in CAD** | `out_compact/bo_gearbox_compact_assembly.step`: the whole gearbox, assembled, every part named (Fusion 360, SolidWorks, FreeCAD, Onshape) |
| **Change the design** | `bo_gearbox_compact.py`: the single source file. It builds everything by itself (`pip install build123d numpy shapely`, then `python bo_gearbox_compact.py`) |

![print plate](compact_print_plate.png)

## Compact version

![compact exploded](compact_exploded_preview.png)
![compact assembled](compact_assembly_preview.png)

Ratio 48 : 1 = (48/12) × (45/15) × (48/12). Every mesh has the same 24 mm centre
distance, so all gears sit on two axles. The middle compound gear spins freely on the
output shaft, as in a TT gearbox. About 46 g PLA if printed solid.

| File | Print notes |
| --- | --- |
| `housing_tray.stl` | Floor down, no supports |
| `housing_lid.stl` | Flat face down, motor sleeve up |
| `motor_pinion.stl` | 12T, presses onto the 2 mm motor shaft |
| `compound_y_48_15.stl` | 48T + 15T, big gear down. Spins on the output shaft |
| `compound_x_45_12.stl` | 45T + 12T, big gear down. Spins on an M3 axle |
| `output_gear_48.stl` | 48T with D-bore, fixed on the shaft |
| `output_shaft.stl` | Prints lying on a flat |
| `axle_spacer.stl` | Small tube on the M3 axle |
| `bo_gearbox_compact_assembly.step` | Every part, assembled and labelled, for CAD |

**Hardware:** 130 DC motor, 5 × M3 × 25 screws + nuts (1 axle, 4 for the lugs; the lugs
are also the chassis mounting holes).

**Assembly:**
1. Push the output shaft down through the output gear and into the hole in the tray
   floor, so 9 mm sticks out underneath.
2. Slide compound Y over the shaft, 15T down, so it sits on the output gear.
3. Push an M3 screw up through the floor hole next to the shaft. Slide compound X on,
   12T down, so it meshes with the output gear and the 15T, then the axle spacer on top.
4. Press the pinion onto the motor shaft, flush with its tip.
5. Fit the lid, slide the motor into the sleeve (its front bushing goes into the lid
   hole), fit the 4 lug screws and the nut on the axle screw, and turn the shaft by
   hand: it should turn freely.

**Print:** 0.4 mm nozzle, **0.12 mm layers for the gears** (module 0.8 teeth are small),
4 walls, 40 % infill on gears, PLA or PETG. Elephant-foot compensation on.

---

## Large version

**One file to print:** `out/bo_gearbox_ALL_PARTS.3mf` has all 8 parts on one 215 × 194 mm
plate (fits a 220 × 220 mm bed), each already in its print orientation. For CAD:
`out/bo_gearbox_assembly.step`. Source: `bo_gearbox.py` (single file).

![large print plate](print_plate.png)

![exploded](exploded_preview.png)
![assembled](assembly_preview.png)

A complete gearbox for a standard **130-size DC motor** (the motor inside yellow BO/TT
robot motors), with a **double-D output shaft that fits standard BO/TT robot wheels**
(5.4 mm round, 3.7 mm across the flats), coming out of both sides.

| | |
| --- | --- |
| Ratio | 48 : 1 = (36/12) × (48/12) × (48/12) |
| Output speed | ≈ 130–250 rpm no load at 3–6 V (depends on the motor) |
| Gears | Module 1.0, 20° involute, 12T pinions with +0.3 profile shift (no undercut) |
| Housing | 106.6 × 94.4 × 21.8 mm, plus a 16 mm motor sleeve on the lid |
| Checks | Every part is one watertight solid; no two parts overlap when assembled |
| Plastic | ≤ 85 g PLA in total (that is if printed solid) |

### Files (`out/`)

Each STL is already turned to its print orientation. Just drop it on the bed.

| File | Qty | Print notes |
| --- | --- | --- |
| `housing_tray.stl` | 1 | Floor down, no supports |
| `housing_lid.stl` | 1 | Flat face down, motor sleeve up, no supports |
| `motor_pinion.stl` | 1 | 12T, presses onto the 2 mm motor shaft |
| `compound_a_36_12.stl` | 1 | 36T + 12T, big gear down |
| `compound_b_48_12.stl` | 1 | 48T + 12T, big gear down |
| `output_gear_48.stl` | 1 | 48T with hub, D-bore |
| `output_shaft.stl` | 1 | Prints lying on a flat: strongest that way |
| `axle_spacer.stl` | 1 | Small tube for compound B's axle |
| `bo_gearbox_assembly.step` | | All parts, assembled and labelled, for CAD |

**Print settings:** PLA or PETG, 0.4 mm nozzle, **0.12–0.16 mm layers for the gears**
(0.2 mm is fine for tray and lid), 4 walls on gears and shaft, 30–50 % infill on gears,
20 % on the housing. Check that the first layer isn't squished wider ("elephant foot"),
which makes gears bind. Turn on "elephant foot compensation" if your slicer has it.

### Hardware

- 1 × 130 DC motor (FA-130 / RF-130 type, 20 mm can with 15 mm flats, 2 mm shaft)
- 6 × M3 × 25 screws + 6 × M3 nuts:
  - 2 are the axles of compound A and compound B
  - 4 close the box through the lugs, and are also the mounting holes for your chassis
- A little grease or PTFE lube on the teeth (optional, makes it quieter)

### Assembly

1. Push the **output shaft** through the output gear's D-bore (the gear's hub faces up).
   Drop the shaft into the big hole in the tray floor.
2. From under the tray, push an M3 × 25 screw up through the hole next to the small
   pillar. Slide **compound A** onto it, small gear down, so it rests on the pillar.
3. Push the second M3 screw up through the remaining hole. Slide **compound B** onto
   it, small gear down, so the small gear meshes with the output gear, then the
   **axle spacer** on top of it.
4. Press the **motor pinion** onto the motor shaft, flush with the tip of the shaft.
5. Put the **lid** on so both axle screws and the output shaft come through their holes.
   Slide the motor into the sleeve: its front bushing goes into the lid hole and the
   pinion meshes with compound A's 36T gear. Fit the 4 lug screws and the nuts on the
   axle screws. Tighten until snug, then turn the output by hand: it should turn freely.
6. Add a drop of hot glue or a zip tie at the sleeve slot if the motor is loose.

## Change either version

`bo_gearbox_compact.py` and `bo_gearbox.py` rebuild everything
(`pip install build123d shapely numpy`, then `python gearbox/bo_gearbox_compact.py`,
about 1 minute). `BACKLASH`, the fits (`MOTOR_FIT`,
`D_FIT`, `AXLE_HOLE`) and the tooth counts are at the top of the file. Before writing
any files, the script checks that every part is a single valid solid and that no two
parts overlap.
