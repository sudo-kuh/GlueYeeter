# Squeeze-bottle glue gun, v3 (modelled on the reference photos, with pressure plate)

## Parts (no supports needed)
| STL | How it lies (already oriented) | Suggested |
|---|---|---|
| body_side_A.stl | outer face down | 3 walls, 20% infill |
| body_side_B_screws.stl | outer face down | 3 walls, 20% infill |
| trigger.stl | flat on its side | 4 walls, 40% infill (takes the squeeze load) |
| pressure_plate.stl | flat on its side | 100% infill, it's small |
| stand.stl | as is | 15% infill |
| adapter_30mm_bottle.stl | on its end | optional, for ~30 mm bottles |

PLA or PETG, 0.2 mm layers. Each half is 94 × 144 mm on the bed.

## Hardware
- 6 × M3×20 screws. They go in from side B and bite into 2.7 mm pilot holes in side A, so the label side stays clean.
  If you'd rather use heat-set inserts in side A, change `PILOT_D` to 4.0 in src/build.py.
- 1 × M4×50 bolt with an M4 nyloc nut for the trigger pivot (head on side A, like the original's visible pivot).

## Assembly
1. Lay side B down with the inside facing up, and press the M4 nut into its hex pocket.
2. Put the trigger on its pivot boss. Its arm rests on the small rib at the back (the trigger's rest stop).
   Set the pressure plate in the window in the bore floor, with its groove sitting on the arm's round tip.
   The plate rocks freely, so it stays flat against the bottle and squeezes along about 36 mm of it.
   Without a bottle in the gun the plate is loose and can drop into the bore; just set it back on the tip.
3. Put side A on and fit the 6 screws plus the pivot bolt. Tighten the bolt until the trigger swings freely with no play.
4. Slide the bottle in from the back until its shoulder stops against the chin at the front.
   For smaller bottles, push the adapter in along the top of the bore first.

## Stand
The gun leans nose-down into the cup. The nozzle goes into the well, which has room underneath for a damp sponge.
The side pocket holds a spare plug. The trigger sits between the two fins without taking any weight.

## Tuning (top of src/build.py, then `python3 src/build.py`)
`BOTTLE_D`, `CHIN_FRONT` (where the bottle's cylinder ends), `NECK_R`, `NOZZLE_LEN` (stand height),
`SMALL_BOTTLE_D` (adapter), `PILOT_D`.

## Repo layout
- `stl/` printable parts, already oriented for printing
- `src/build.py` parametric model (`pip install manifold3d trimesh numpy`, then `python3 src/build.py` regenerates `stl/`)
- `src/render.py`, `src/zrender.py` preview renders (`python3 src/render.py side persp inside squeeze stand`)
- `images/` previews and the mechanism cut-away
