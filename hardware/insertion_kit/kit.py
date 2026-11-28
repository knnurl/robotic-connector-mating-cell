"""Peg-in-hole insertion kit for the FR3 (INSERTION_PLAN.md, Step 1).

Parametric CadQuery script. Writes into out/ next to this file:
  peg, hole_block, coupon  ->  .step, .stl, .svg (a view to check by eye)
  kit_frames.yaml          ->  the geometry the robot software needs
  marker_card_id3.svg/.pdf ->  the marker card to print (PDF if Inkscape is found)
and prints a self-check (validity, bounding boxes, hole diameters at
mid-depth, the thinnest wall between features).

Run:  env -u PYTHONPATH ~/.venvs/cadquery/bin/python kit.py
(the venv has cadquery and opencv-python-headless). All dimensions in mm.
"""
import shutil
import subprocess
from pathlib import Path

import cadquery as cq

OUT = Path(__file__).resolve().parent / "out"

# --- Peg: frame origin at the tip-face centre, Z out of the tip (body z in [-L, 0])
PEG_D = 20.0
PEG_L = 70.0
PEG_TIP_CHAMFER = 1.0     # x 45 deg, insertion end
PEG_TOP_CHAMFER = 0.5     # x 45 deg, the end it prints standing on

# --- Hole block: frame origin at the top-face centre, Z up, X toward the 0.1 hole
BLOCK = (100.0, 60.0, 35.0)                 # X, Y, Z
HOLE_X = (-30.0, 0.0, 30.0)
HOLE_Y = 13.1             # spec +10.0; moved for 3 mm walls (see README)
HOLE_D = (20.5, 20.2, 20.1)
HOLE_LABEL = ("0.5", "0.2", "0.1")          # nominal diametral clearance
HOLE_DEPTH = 25.0         # flat bottom
HOLE_CHAMFER = 2.0        # x 45 deg entry
LABEL_FACE_Z = -7.0       # label centre height on the -Y side face
                          # (spec: top face at y=+25; no room, see README)

MARKER_ID = 3
MARKER_SIZE = 21.0        # black square; printed on paper with a white border
MARKER_POCKET = 25.0
MARKER_POCKET_DEPTH = 0.6
MARKER_XY = (0.0, -14.5)  # spec (0, -17); moved for 3 mm walls
# Key: the pocket's -X/-Y corner is chamfered, and so is the card's (marker
# bottom-left), so the card fits only with the marker's top edge (+Y) toward
# the holes. The chamfer must leave >= MARKER_MIN_WHITE of white paper at the
# marker's corner: a 5 mm one would cut 1.4 mm off the black square.
MARKER_KEY_CHAMFER = 2.0  # x 45 deg, pocket and card alike
MARKER_CARD = 24.6        # card side: 0.2 mm clearance each side in the pocket
MARKER_MIN_WHITE = 1.0
MARKER_DICT = "DICT_6X6_250"
ARROW_XY = (18.0, -14.5)  # engraved arrow beside the pocket, pointing +Y
ARROW_LEN = 6.0
ARROW_DEPTH = 0.4

BOLT_XY = ((-41.5, -21.5), (41.5, -21.5),   # spec (+-42, +-22); moved for
           (-41.5, -4.2), (41.5, -4.2))     # 3 mm walls (see README)
BOLT_THROUGH_D = 6.6      # M6 clearance
BOLT_CBORE_D = 11.0
BOLT_CBORE_DEPTH = 6.0

# --- Coupon: printer-tolerance test; frame origin at the top-face centre
COUPON = (100.0, 66.0, 15.0)                # spec 80 x 20 x 15: 7 x 20 mm holes do not fit
COUPON_HOLES = (  # (diameter, x, y): two rows, through
    (20.0, -36.0, -12.0), (20.1, -12.0, -12.0), (20.2, 12.0, -12.0), (20.3, 36.0, -12.0),
    (20.4, -24.0, 12.0), (20.5, 0.0, 12.0), (20.6, 24.0, 12.0),
)
COUPON_LABEL_DY = 15.6    # label centre from its hole centre, outward in Y

# --- Engraving
TEXT_SIZE = 5.0           # font size (digit height ~3.8 mm)
ENGRAVE_DEPTH = 0.6
FONT = "DejaVu Sans"
MIN_WALL = 3.0
EXT = 1.0                 # cutters overshoot the open face by this much

STL_TOL, STL_ANG_TOL = 0.01, 0.1
FONT_FALLBACK_USED = False


def revolve_z(profile):
    """Solid of revolution about Z from (r, z) points."""
    return cq.Workplane("XZ").polyline(profile).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()


def peg():
    r, t, c = PEG_D / 2, PEG_TIP_CHAMFER, PEG_TOP_CHAMFER
    return revolve_z([(0, 0), (r - t, 0), (r, -t), (r, -PEG_L + c), (r - c, -PEG_L), (0, -PEG_L)])


def blind_hole(d, depth, chamfer, x, y):
    r = d / 2
    return revolve_z([(0, -depth), (r, -depth), (r, -chamfer), (r + chamfer, 0),
                      (r + chamfer, EXT), (0, EXT)]).translate(cq.Vector(x, y, 0))


def cyl(d, z0, z1, x, y):
    return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0))


def prism(pts, depth):
    """Top-face pocket cutter: polygon (x, y) from z=-depth up through the top."""
    return cq.Workplane("XY").workplane(offset=-depth).polyline(pts).close().extrude(depth + EXT).val()


def label(text, n_dots, plane, origin):
    """Engraving cutter: the text, or n dots if no font is usable. `plane` is
    'XY' (top face, cuts down) or 'XZ' (-Y side face, cuts toward +Y)."""
    global FONT_FALLBACK_USED
    o = cq.Vector(*origin)
    wp = cq.Workplane(cq.Plane(o, (1, 0, 0), (0, 0, 1) if plane == "XY" else (0, -1, 0)))
    wp = wp.workplane(offset=-ENGRAVE_DEPTH)
    try:
        s = wp.text(text, TEXT_SIZE, ENGRAVE_DEPTH + EXT, font=FONT,
                    halign="center", valign="center").val()
        if not s.isValid() or s.Volume() <= 0:
            raise ValueError("empty text")
        return s
    except Exception:
        FONT_FALLBACK_USED = True
        pts = [((i - (n_dots - 1) / 2) * 2.5, 0) for i in range(n_dots)]
        return wp.pushPoints(pts).circle(0.6).extrude(ENGRAVE_DEPTH + EXT).val()


def block_cutters():
    bx, by, bz = BLOCK
    cut = {}
    for i, (x, d) in enumerate(zip(HOLE_X, HOLE_D)):
        cut[f"hole {HOLE_LABEL[i]}"] = blind_hole(d, HOLE_DEPTH, HOLE_CHAMFER, x, HOLE_Y)
        cut[f"label {HOLE_LABEL[i]}"] = label(HOLE_LABEL[i], i + 1, "XZ", (x, -by / 2, LABEL_FACE_Z))
    mx, my = MARKER_XY
    x0, y0, s, c = mx - MARKER_POCKET / 2, my - MARKER_POCKET / 2, MARKER_POCKET, MARKER_KEY_CHAMFER
    cut["marker pocket"] = prism([(x0 + c, y0), (x0 + s, y0), (x0 + s, y0 + s), (x0, y0 + s), (x0, y0 + c)],
                                 MARKER_POCKET_DEPTH)
    ax, ay, h = ARROW_XY[0], ARROW_XY[1], ARROW_LEN / 2   # shaft 1.2 wide, head 3.6 x 2.5
    cut["arrow"] = prism([(ax + dx, ay + dy) for dx, dy in (
        (-0.6, -h), (0.6, -h), (0.6, h - 2.5), (1.8, h - 2.5), (0, h), (-1.8, h - 2.5), (-0.6, h - 2.5))],
        ARROW_DEPTH)
    for i, (x, y) in enumerate(BOLT_XY):
        cut[f"bolt {x:+.1f},{y:+.1f}"] = cyl(BOLT_THROUGH_D, -bz - EXT, EXT, x, y).fuse(
            cyl(BOLT_CBORE_D, -BOLT_CBORE_DEPTH, EXT, x, y)).clean()
    return cut


def coupon_cutters():
    cx, cy, cz = COUPON
    cut = {}
    for d, x, y in COUPON_HOLES:
        cut[f"hole {d:.1f}"] = cyl(d, -cz - EXT, EXT, x, y)
        ly = y + (COUPON_LABEL_DY if y > 0 else -COUPON_LABEL_DY)
        cut[f"label {d:.1f}"] = label(f"{d:.1f}", round((d - 19.9) * 10), "XY", (x, ly, 0))
    return cut


def box_top_at_zero(size):
    return cq.Solid.makeBox(*size, cq.Vector(-size[0] / 2, -size[1] / 2, -size[2]))


def make(size, cutters):
    s = box_top_at_zero(size)
    for c in cutters.values():
        s = s.cut(c)
    return s.clean()


def thinnest_walls(size, cutters):
    """Min distance between every pair of cutters, and from each cutter to
    every outer face it does not open through. Returns sorted (mm, what)."""
    body = box_top_at_zero(size)
    res = []
    names = list(cutters)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            res.append((cutters[a].distance(cutters[b]), f"{a} <-> {b}"))
        clipped = cutters[a].intersect(body)
        for f in body.Faces():
            dist = clipped.distance(f)
            if dist > 1e-6:                      # 0 = the face it opens through
                nx, ny, nz = f.normalAt().toTuple()
                n = "XYZ"[max(range(3), key=lambda k: abs((nx, ny, nz)[k]))]
                sign = "+" if nx + ny + nz > 0 else "-"
                res.append((dist, f"{a} <-> {sign}{n} face"))
    return sorted(res)


def mid_section_diameters(solid, z):
    plane = cq.Face.makePlane(400, 400, cq.Vector(0, 0, z), cq.Vector(0, 0, 1))
    sec = solid.intersect(plane)
    return sorted(round(2 * e.radius(), 3) for e in sec.Edges() if e.geomType() == "CIRCLE")


def export(name, shape, proj):
    for ext in ("step", "stl"):
        cq.exporters.export(shape, str(OUT / f"{name}.{ext}"),
                            tolerance=STL_TOL, angularTolerance=STL_ANG_TOL)
    cq.exporters.export(shape, str(OUT / f"{name}.svg"),
                        opt={"projectionDir": proj, "showHidden": True,
                             "width": 800, "height": 600})


def marker_card():
    """A4 page in mm: the marker centred on its card outline (grey cut line),
    the key chamfer at the marker's bottom-left, and a 50 mm bar to check the
    printed scale. PDF via Inkscape when it is installed."""
    import cv2
    s, m, c = MARKER_CARD, MARKER_SIZE, MARKER_KEY_CHAMFER
    white = ((s - m) - c) / 2 ** 0.5           # paper left at the marker's cut corner
    assert white >= MARKER_MIN_WHITE, f"key chamfer leaves {white:.2f} mm white at the marker corner"
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, MARKER_DICT))
    n = d.markerSize + 2                       # modules across, black border included
    bits = cv2.aruco.generateImageMarker(d, MARKER_ID, n)   # 1 px per module, row 0 = top
    W, H = 210.0, 297.0
    x0, y0 = (W - s) / 2, (H - s) / 2          # card top-left (SVG y runs down)
    mx, my, q = x0 + (s - m) / 2, y0 + (s - m) / 2, m / n
    white_px = "".join(f"M{mx + j * q:.4f} {my + i * q:.4f}h{q:.4f}v{q:.4f}h{-q:.4f}z"
                       for i in range(n) for j in range(n) if bits[i, j] > 127)
    cut = [(x0, y0), (x0 + s, y0), (x0 + s, y0 + s), (x0 + c, y0 + s), (x0, y0 + s - c)]
    bar_y = y0 + s + 25
    txt = lambda x, y, t, a="middle": (f'<text x="{x}" y="{y}" text-anchor="{a}" font-size="3.5" '
                                       f'font-family="DejaVu Sans, sans-serif">{t}</text>')
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">',
           f'<rect width="{W}" height="{H}" fill="white"/>',
           txt(W / 2, 30, f"ArUco {MARKER_DICT} id {MARKER_ID}, {m:.1f} mm - insertion hole block marker card"),
           txt(W / 2, 37, "Print at 100 % / actual size (no fit to page): the bar below must measure 50.0 mm."),
           txt(W / 2, 44, "Cut along the grey line, corner included. The card fits the pocket one way only:"),
           txt(W / 2, 51, "marker top edge (+Y) toward the holes."),
           txt(W / 2, y0 - 4, "TOP - toward the holes"),
           f'<rect x="{mx}" y="{my}" width="{m}" height="{m}" fill="black" shape-rendering="crispEdges"/>',
           f'<path d="{white_px}" fill="white" shape-rendering="crispEdges"/>',
           '<polygon points="' + " ".join(f"{x:.4f},{y:.4f}" for x, y in cut)
           + '" fill="none" stroke="#999999" stroke-width="0.1"/>',
           f'<path d="M{W / 2 - 25} {bar_y - 2}v4M{W / 2 - 25} {bar_y}h50M{W / 2 + 25} {bar_y - 2}v4" '
           'fill="none" stroke="black" stroke-width="0.2"/>',
           txt(W / 2, bar_y + 6, "50.0 mm"),
           "</svg>"]
    path = OUT / f"marker_card_id{MARKER_ID}.svg"
    path.write_text("\n".join(svg) + "\n")
    if shutil.which("inkscape"):
        subprocess.run(["inkscape", str(path), f"--export-filename={path.with_suffix('.pdf')}"],
                       check=True, capture_output=True)
    print(f"marker card: {path.name}{' + .pdf' if shutil.which('inkscape') else ' (no Inkscape: no PDF)'}, "
          f"white at the cut corner {white:.2f} mm")


def fmt(v):
    return "[" + ", ".join(f"{x:.2f}" for x in v) + "]"


def frames_yaml():
    mx, my = MARKER_XY
    m = (mx, my, -MARKER_POCKET_DEPTH)          # marker on the pocket floor
    L = ["# Written by kit.py - regenerate, do not edit. Units mm, degrees.",
         "# Block frame: origin at the top-face centre, Z up out of the top face,",
         "#   X along the hole row toward the 0.1 hole.",
         "# Marker frame: centred on the pocket floor (paper thickness ~0.1 mm",
         "#   neglected), axes parallel to the block frame (marker top edge toward",
         "#   the holes: marker +Y = block +Y). The pocket is keyed: its -X/-Y",
         f"#   corner is chamfered {MARKER_KEY_CHAMFER:.1f} mm, as is the card's (marker bottom-left,",
         f"#   out/marker_card_id{MARKER_ID}.*), so the card fits only that way round.",
         "# Hole top centre: on the top face, on the hole axis; the hole runs -Z.",
         "block:",
         f"  size_mm: {fmt(BLOCK)}",
         "marker:",
         f"  id: {MARKER_ID}",
         f"  size_mm: {MARKER_SIZE:.2f}",
         f"  pocket_mm: {fmt((MARKER_POCKET, MARKER_POCKET, MARKER_POCKET_DEPTH))}",
         "  T_block_marker:",
         f"    xyz_mm: {fmt(m)}",
         "    rpy_deg: [0.0, 0.0, 0.0]",
         "holes:"]
    for x, d, lab in zip(HOLE_X, HOLE_D, HOLE_LABEL):
        L += [f"  - name: c{lab}",
              f"    nominal_diameter_mm: {d:.2f}",
              f"    nominal_clearance_mm: {d - PEG_D:.2f}",
              f"    depth_mm: {HOLE_DEPTH:.2f}",
              f"    entry_chamfer_mm: {HOLE_CHAMFER:.2f}   # x 45 deg",
              f"    top_centre_block_mm: {fmt((x, HOLE_Y, 0.0))}",
              "    T_marker_hole:",
              f"      xyz_mm: {fmt((x - m[0], HOLE_Y - m[1], -m[2]))}",
              "      rpy_deg: [0.0, 0.0, 0.0]"]
    L += ["peg:   # frame: origin at the tip-face centre, Z out of the tip",
          f"  diameter_mm: {PEG_D:.2f}",
          f"  length_mm: {PEG_L:.2f}",
          f"  tip_chamfer_mm: {PEG_TIP_CHAMFER:.2f}   # x 45 deg",
          f"  top_chamfer_mm: {PEG_TOP_CHAMFER:.2f}   # x 45 deg"]
    (OUT / "kit_frames.yaml").write_text("\n".join(L) + "\n")


def check(name, shape, size):
    bb = shape.BoundingBox()
    got = (bb.xlen, bb.ylen, bb.zlen)
    ok = shape.isValid() and all(abs(g - s) < 1e-3 for g, s in zip(got, size))
    print(f"{name:11s} valid={shape.isValid()} bbox={fmt(got)} expected={fmt(size)} "
          f"volume={shape.Volume() / 1000:.1f} cm3 {'OK' if ok else 'FAIL'}")
    return ok


def main():
    OUT.mkdir(exist_ok=True)
    ok = True
    p = peg()
    ok &= check("peg", p, (PEG_D, PEG_D, PEG_L))
    print(f"  diameter at mid-length: {mid_section_diameters(p, -PEG_L / 2)}")
    export("peg", p, (-1.0, -1.0, 0.6))

    for name, size, cutters, z_mid, proj in (
            ("hole_block", BLOCK, block_cutters(), -HOLE_DEPTH / 2, (0.6, -1.0, 1.0)),
            ("coupon", COUPON, coupon_cutters(), -COUPON[2] / 2, (0.3, -0.6, 1.0))):
        s = make(size, cutters)
        ok &= check(name, s, size)
        print(f"  hole diameters at z={z_mid}: {mid_section_diameters(s, z_mid)}")
        walls = thinnest_walls(size, cutters)
        print("  thinnest walls: " + "; ".join(f"{d:.2f} {w}" for d, w in walls[:4]))
        if walls[0][0] < MIN_WALL - 1e-6:
            print(f"  WALL BELOW {MIN_WALL} mm")
            ok = False
        export(name, s, proj)

    frames_yaml()
    marker_card()
    if FONT_FALLBACK_USED:
        print("NOTE: no usable font, labels engraved as 1/2/3... dot patterns")
    print("ALL OK" if ok else "CHECK FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
