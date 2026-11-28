# Insertion kit: peg, hole block, tolerance coupon

The 3D-printed peg-in-hole kit for the FR3 insertion experiment
(`INSERTION_PLAN.md`, Step 1). `kit.py` is the single parametric source (all
dimensions are named constants at its top, in mm); `out/` is generated.

| Part | File | What it is |
|---|---|---|
| Peg | `out/peg.*` | Round, 20.0 mm diameter, 70.0 mm long, 1.0 mm x 45 deg chamfer at the tip, 0.5 mm x 45 deg at the top |
| Hole block | `out/hole_block.*` | 100 x 60 x 35 mm. Three blind holes 20.5 / 20.2 / 20.1 mm (nominal clearance 0.5 / 0.2 / 0.1 mm), 25 mm deep, flat bottom, 2.0 mm x 45 deg entry chamfer. Keyed pocket for ArUco marker id 3, with a +Y arrow beside it. Four M6 counterbored through-holes |
| Coupon | `out/coupon.*` | 100 x 66 x 15 mm, seven through-holes 20.0 ... 20.6 mm, each size engraved. Printer-tolerance test |
| Marker card | `out/marker_card_id3.svg/.pdf` | A4, to print: DICT_6X6_250 id 3, 21.0 mm, on a 24.6 mm card outline with the key corner cut |

Each part has `.step` (CAD), `.stl` (slicer) and `.svg` (a view to check by
eye). `out/kit_frames.yaml` holds the geometry the robot software needs.

## Frames

- **Block frame:** origin at the top-face centre, Z up out of the top face,
  X along the hole row toward the 0.1 hole. The STEP/STL use this frame.
- **Marker frame:** centred on the floor of the 25 x 25 mm marker pocket
  (0.6 mm below the top face; the paper's ~0.1 mm is neglected), axes
  parallel to the block frame. The marker's **top edge points toward the
  holes** (marker +Y = block +Y). A marker turned 90 or 180 deg would send
  the robot to the wrong place, so the pocket is **keyed**: its -X/-Y corner
  is chamfered 2 mm x 45 deg, and the printed card has the same corner cut
  (the marker's bottom-left), so it lies flat in the pocket only the right
  way round. The engraved arrow beside the pocket points +Y. The chamfer is
  2 mm, not more: the card has 1.8 mm of white around the black square, and
  2 mm leaves 1.1 mm of white at the cut corner (5 mm would cut 1.4 mm off
  the black square).
- **Check before a run:** on the camera image the marker's +Y axis must
  point at the holes.
- **Hole:** top centre = on the top face, on the hole axis; the hole runs -Z.
- **Peg:** origin at the tip-face centre, Z along the axis out of the tip
  (the body is z = -70 ... 0). The STEP/STL use this frame.

Top view of the block (mm, block frame):

```
  +Y
   ^  +------------------------------------------------+ y=+30
   |  |      .--.          .--.          .--.          |
   |  |     ( 0.5)        ( 0.2)        ( 0.1)         | holes, y=+13.1
   |  |      '--'          '--'          '--'          |
   |  | (o)               +----+  ^                (o) | M6, y=-4.2
   |  |                   | id3|  |  arrow, x=+18    | pocket centre (0, -14.5)
   |  | (o)               \----+                   (o) | M6, y=-21.5
   |  +------------------------------------------------+ y=-30
   |   x=-50  -30          0           +30          +50
   +--------------------------------------------------> +X
      (M6 at x=+-41.5; labels 0.5/0.2/0.1 engraved on the -Y side face;
       \ = the pocket's key chamfer)
```

| Hole | Nominal dia | Top centre, block frame | T_marker_hole xyz (rpy 0,0,0) |
|---|---|---|---|
| c0.5 | 20.5 | (-30.0, 13.1, 0.0) | (-30.0, 27.6, 0.6) |
| c0.2 | 20.2 | (0.0, 13.1, 0.0) | (0.0, 27.6, 0.6) |
| c0.1 | 20.1 | (30.0, 13.1, 0.0) | (30.0, 27.6, 0.6) |

All holes 25.0 deep, 2.0 mm entry chamfer. These are CAD values: a printed
block differs, so check the marker position against the holes with calipers.

## Layout changes from the plan's first sketch

Every wall between features is >= 3 mm (`kit.py` checks it; the thinnest are
exactly 3.0 mm). To get there: holes moved from y=+10 to **+13.1**, the
marker pocket from (0, -17) to **(0, -14.5)** (it was 0.5 mm from the edge),
the M6 holes from (+-42, +-22) to **(+-41.5, -21.5)** and **(+-41.5, -4.2)**
(the +Y pair cut into the outer holes' chamfers and the edges), and the hole
labels from the top face to the **-Y side face** (no 3 mm-clear room left on
top). The coupon is 100 x 66 mm, two rows, instead of 80 x 20 mm: seven
20 mm holes do not fit in that.

## Printing

- PLA or PETG, 0.2 mm layers, **>= 4 walls** (perimeters), 20-40 % infill.
- **Block** and **coupon**: top face up, holes vertical. No supports: hole
  bottoms, counterbores and the pocket are floors, the chamfers widen upward.
- **Peg**: standing on its top end, tip up. Printed vertically the round
  section is traced by the perimeters, so it is truly round and smooth along
  the insertion direction; lying down it prints flattened, stepped across
  the contact line and needs supports. The first-layer squish lands on the
  top end (the 0.5 mm chamfer takes it), not on the tip.
- Block in a light colour: the pocket rim then reads as white around the card.
- **Marker card**: print the PDF at 100 % / actual size (no fit to page),
  check the 50 mm bar with calipers, cut along the grey line including the
  corner, and glue it flat into the pocket.

## FDM holes print undersize - use the coupon

Printed holes come out roughly 0.1-0.3 mm small (and the peg can be off
too), so the nominal clearances are not the real ones. Print the coupon with
the **same** printer, material, settings and orientation as the block, then
push the printed peg into each coupon hole: the smallest hole the peg slides
into freely shows the printer's offset. If the block's tightest hole will be
tighter than the peg, either ream/drill it to size or raise `HOLE_D` in
`kit.py` by the offset and reprint.

## Measure after printing

Measure each block hole (pin gauges best, else caliper inside jaws at two
angles, mid-depth and at the entry) and the peg diameter. The **measured**
diameters, not the nominal ones, are the experiment's clearances - keep them
with the run's notes (the robot software needs only the CAD geometry, in
`tools/fr3/fr3_params.yaml` insert_*); the clearance is measured hole minus
measured peg.

## Mounting

The block takes up to ~20 N sideways during the search. Screw it to the
table through the four M6 counterbores (M6 socket head; 29 mm of block
under the head, so length = 29 mm + thread engagement), or clamp it at both
ends. Snug, not tight: plastic creeps under a crushing bolt load.

## Regenerate

```bash
python3 -m venv ~/.venvs/cadquery    # once:
~/.venvs/cadquery/bin/pip install cadquery opencv-python-headless
cd hardware/insertion_kit
env -u PYTHONPATH ~/.venvs/cadquery/bin/python kit.py
```

`env -u PYTHONPATH` keeps the sourced ROS packages out of the venv. The run
takes about a minute and ends with `ALL OK` (validity, bounding boxes, hole
diameters at mid-depth, walls >= 3 mm). Built with CadQuery 2.7.0; labels use
the DejaVu Sans font (without a usable font they become 1/2/3... dots). The
card's marker comes from OpenCV's `cv2.aruco`; its PDF needs Inkscape.
