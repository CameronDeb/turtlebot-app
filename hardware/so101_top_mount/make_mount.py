"""SO-101 arm mount for the TurtleBot 4 top plate: one place for all the numbers.

Run:  python make_mount.py
Writes, next to this file:
  params.scad          numbers for so101_top_mount.scad (open that in OpenSCAD, F6, export STL)
  drill_template.svg   1:1 drilling template for the top plate (print at 100 %, check the 50 mm ruler)
  preview.png          top view: plate, standoffs, adapter, arm base, holes

Frame (everything in mm): origin = midpoint between the two FRONT standoff screws on the top plate,
+X = robot forward, +Y = robot left. Seen from above.

Values marked MEASURE are from the TurtleBot 4 CAD / our notes and must be checked on the robot
before printing or drilling (see README.md).
"""
import csv
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------- robot top plate (MEASURE) ----
FRONT_PAIR_SPACING = 181.0   # MEASURE: centre-to-centre of the two front top-plate screws (CAD: 181 or 229)
EDGE_AHEAD = 78.0            # MEASURE: from the line between those screws, straight forward to the plate's front edge
PLATE_RADIUS = 135.0         # CAD: plate is a 270 mm circle with one flat edge
FLAT_FRONT = False           # MEASURE: is the plate's flat edge (250 mm across) at the front?
FLAT_HALF = 125.0            # CAD: centre to the flat edge
PLATE_CENTRE_X = EDGE_AHEAD - (FLAT_HALF if FLAT_FRONT else PLATE_RADIUS)
PLATE_THICKNESS = 4.0        # MEASURE (CAD: 4 mm)
PAIR_GAP = 107.0             # CAD: front pair to back pair
BACK_PAIR_SPACING = 229.0    # CAD (the other pair)

# ---------------------------------------------------------------- SO-101 base (from Base_SO101.stl) ----
WING_HOLES = [(31.75, -7.5), (-31.75, -7.5), (27.78, 62.28), (-27.78, 62.28)]  # base (x, z); pan axis at (0, 0)
BASE_FRONT_Z = -16.0         # base's front face (arm side) in base z
OUTLINE = [(float(r["x"]), float(r["z"]))
           for r in csv.DictReader(l for l in open(HERE / "so101_base_outline.csv") if not l.startswith("#"))]

# ---------------------------------------------------------------- design choices ----
FRONT_MARGIN = 14.0          # base front face sits this far behind the plate edge, so its corners stay on the plate
PAN_X = EDGE_AHEAD - FRONT_MARGIN + BASE_FRONT_Z   # pan axis position in the mount frame
T = 12.0                     # adapter thickness
POCKET = 3.0                 # locating pocket depth (base ribs are 2.4 mm tall, so the solid wing edge sits in it)
POCKET_CLEAR = 0.3           # per side
INSERT_D = 5.6               # M4 heat-set insert hole (check your inserts' spec; 5.6-6.0 typical)
INSERT_DEPTH = 8.5
CLEAR_D = 4.5                # M4 clearance
HEAD_D = 8.0                 # counterbore for M4 socket head
UNDER_HEAD = 5.0             # material left under a counterbored head
BAR_W = 24.0                 # width of the arms that reach to the standoff screws
EDGE_KEEP = 3.0              # stay this far inside the plate outline


def base_to_mount(x, z):
    """Base (x across, z front-/back+) -> mount (X forward, Y left). Arm faces forward."""
    return (PAN_X - z, -x)


arm_holes = [base_to_mount(*p) for p in WING_HOLES]
arm_outline = [base_to_mount(*p) for p in OUTLINE]
ox = [p[0] for p in arm_outline]
oy = [p[1] for p in arm_outline]
standoff_holes = [(0.0, FRONT_PAIR_SPACING / 2), (0.0, -FRONT_PAIR_SPACING / 2)]

# central block around the arm base, with room for the new through-bolts beside it
BLOCK_X0 = min(ox) - 10.0
BLOCK_X1 = max(ox) + FRONT_MARGIN - 0.5        # up to ~0.5 mm short of the plate edge
def half_width_near(x, band=6.0):
    """Widest |Y| of the arm base outline within +-band of X = x."""
    return max(abs(py) for px, py in arm_outline if abs(px - x) <= band)


BOLT_CLEAR = 7.0                                # bolt centre to the arm base outline
FRONT_BOLT_X = PAN_X - 8.0                      # beside the narrow front of the base, away from the round edge
REAR_BOLT_X = BLOCK_X0 + 10.0
front_y = half_width_near(FRONT_BOLT_X) + BOLT_CLEAR
rear_y = half_width_near(REAR_BOLT_X) + BOLT_CLEAR
BLOCK_HALF_W = max(max(abs(y) for y in oy) + 8.0, front_y + 8.0, rear_y + 8.0)
new_bolts = [(FRONT_BOLT_X, front_y), (FRONT_BOLT_X, -front_y),
             (REAR_BOLT_X, rear_y), (REAR_BOLT_X, -rear_y)]


def inside_plate(p, margin):
    in_circle = math.hypot(p[0] - PLATE_CENTRE_X, p[1]) <= PLATE_RADIUS - margin
    return in_circle and (not FLAT_FRONT or p[0] <= EDGE_AHEAD - margin)


def checks():
    out = []
    for name, pts, m in [("new bolt", new_bolts, 10.0), ("standoff screw", standoff_holes, 8.0)]:
        for p in pts:
            if not inside_plate(p, m):
                out.append(f"{name} at ({p[0]:.1f}, {p[1]:.1f}) is within {m} mm of the plate edge")
    for x, y in arm_outline:
        if not inside_plate((x, y), EDGE_KEEP + 2.0):
            out.append(f"arm base outline at ({x:.1f}, {y:.1f}) is off the plate or too near its edge")
            break
    for p in new_bolts:
        if p[1] > BLOCK_HALF_W - 6:
            out.append(f"new bolt at ({p[0]:.1f}, {p[1]:.1f}) is too close to the adapter's side")
        if any(math.hypot(p[0] - a[0], p[1] - a[1]) < 10 for a in standoff_holes):
            out.append(f"new bolt at ({p[0]:.1f}, {p[1]:.1f}) is too close to a standoff screw")
    return out


def write_scad_params():
    f = lambda v: f"{v:.3f}"
    pts = lambda P: "[" + ", ".join(f"[{f(x)}, {f(y)}]" for x, y in P) + "]"
    lines = [
        "// generated by make_mount.py - edit the numbers there, not here",
        f"T = {f(T)};", f"POCKET = {f(POCKET)};", f"POCKET_CLEAR = {f(POCKET_CLEAR)};",
        f"INSERT_D = {f(INSERT_D)};", f"INSERT_DEPTH = {f(INSERT_DEPTH)};",
        f"CLEAR_D = {f(CLEAR_D)};", f"HEAD_D = {f(HEAD_D)};", f"UNDER_HEAD = {f(UNDER_HEAD)};",
        f"BAR_W = {f(BAR_W)};", f"EDGE_KEEP = {f(EDGE_KEEP)};",
        f"PLATE_CENTRE = [{f(PLATE_CENTRE_X)}, 0];", f"PLATE_RADIUS = {f(PLATE_RADIUS)};",
        f"FLAT_FRONT = {'true' if FLAT_FRONT else 'false'};", f"EDGE_AHEAD = {f(EDGE_AHEAD)};",
        f"BLOCK = [[{f(BLOCK_X0)}, {f(-BLOCK_HALF_W)}], [{f(BLOCK_X1)}, {f(BLOCK_HALF_W)}]];",
        f"ARM_OUTLINE = {pts(arm_outline)};",
        f"ARM_HOLES = {pts(arm_holes)};",
        f"STANDOFF_HOLES = {pts(standoff_holes)};",
        f"NEW_BOLTS = {pts(new_bolts)};",
        f"PAN_AXIS = [{f(PAN_X)}, 0];",
    ]
    (HERE / "params.scad").write_text("\n".join(lines) + "\n")


def write_template():
    """1:1 SVG. Tape it on the plate with the two crosshair circles over the front standoff screws."""
    pad = 20
    xs = [BLOCK_X0 - 30, EDGE_AHEAD + 10]
    ys = [-FRONT_PAIR_SPACING / 2 - 25, FRONT_PAIR_SPACING / 2 + 25]
    W, H = ys[1] - ys[0] + 2 * pad, xs[1] - xs[0] + 2 * pad + 30
    # SVG: right = robot right (-Y), down = robot backward (-X)
    sx = lambda y: pad + (ys[1] - y)
    sy = lambda x: pad + 30 + (xs[1] - x)
    e = []
    e.append(f'<text x="{pad}" y="{pad}" font-size="5" font-family="sans-serif">SO-101 top mount drill template '
             f'(1:1, view from above, FRONT at top). Front screws {FRONT_PAIR_SPACING:g} mm apart. '
             f'Check the 50 mm ruler before use.</text>')
    e.append(f'<line x1="{pad}" y1="{pad + 8}" x2="{pad + 50}" y2="{pad + 8}" stroke="black" stroke-width="0.6"/>'
             f'<text x="{pad + 52}" y="{pad + 10}" font-size="4" font-family="sans-serif">50 mm</text>')
    # plate edge arc
    path = []
    for i in range(0, 361):
        a = math.radians(i)
        x, y = PLATE_CENTRE_X + PLATE_RADIUS * math.cos(a), PLATE_RADIUS * math.sin(a)
        if FLAT_FRONT:
            x = min(x, EDGE_AHEAD)
        if xs[0] <= x <= xs[1] and ys[0] <= y <= ys[1]:
            path.append(f"{sx(y):.2f},{sy(x):.2f}")
    e.append(f'<polyline points="{" ".join(path)}" fill="none" stroke="#888" stroke-width="0.4" stroke-dasharray="3 2"/>')
    # adapter outline (rectangle part) and arm outline
    e.append(f'<rect x="{sx(BLOCK_HALF_W):.2f}" y="{sy(BLOCK_X1):.2f}" width="{2 * BLOCK_HALF_W:.2f}" '
             f'height="{BLOCK_X1 - BLOCK_X0:.2f}" fill="none" stroke="#3a7" stroke-width="0.4"/>')
    e.append('<polygon points="' + " ".join(f"{sx(y):.2f},{sy(x):.2f}" for x, y in arm_outline)
             + '" fill="none" stroke="#37c" stroke-width="0.3"/>')
    for x, y in standoff_holes:  # alignment marks: existing screws
        e.append(f'<circle cx="{sx(y):.2f}" cy="{sy(x):.2f}" r="4.5" fill="none" stroke="red" stroke-width="0.4"/>'
                 f'<line x1="{sx(y) - 7:.2f}" y1="{sy(x):.2f}" x2="{sx(y) + 7:.2f}" y2="{sy(x):.2f}" stroke="red" stroke-width="0.25"/>'
                 f'<line x1="{sx(y):.2f}" y1="{sy(x) - 7:.2f}" x2="{sx(y):.2f}" y2="{sy(x) + 7:.2f}" stroke="red" stroke-width="0.25"/>'
                 f'<text x="{sx(y) + 6:.2f}" y="{sy(x) + 10:.2f}" font-size="3.5" fill="red" font-family="sans-serif">existing screw</text>')
    for i, (x, y) in enumerate(new_bolts, 1):  # holes to drill
        e.append(f'<circle cx="{sx(y):.2f}" cy="{sy(x):.2f}" r="{CLEAR_D / 2:.2f}" fill="none" stroke="black" stroke-width="0.4"/>'
                 f'<line x1="{sx(y) - 5:.2f}" y1="{sy(x):.2f}" x2="{sx(y) + 5:.2f}" y2="{sy(x):.2f}" stroke="black" stroke-width="0.2"/>'
                 f'<line x1="{sx(y):.2f}" y1="{sy(x) - 5:.2f}" x2="{sx(y):.2f}" y2="{sy(x) + 5:.2f}" stroke="black" stroke-width="0.2"/>'
                 f'<text x="{sx(y) + 4:.2f}" y="{sy(x) - 4:.2f}" font-size="4" font-family="sans-serif">D{i} drill 4.5</text>')
    e.append(f'<text x="{sx(0) - 12:.2f}" y="{sy(EDGE_AHEAD) - 3:.2f}" font-size="5" font-family="sans-serif">FRONT</text>')
    svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.1f}mm" height="{H:.1f}mm" '
           f'viewBox="0 0 {W:.1f} {H:.1f}">\n<rect width="100%" height="100%" fill="white"/>\n' + "\n".join(e) + "\n</svg>\n")
    (HERE / "drill_template.svg").write_text(svg)


def write_preview():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle, Polygon
    fig, ax = plt.subplots(figsize=(8, 8))
    # plot with forward = up, left = left
    P = lambda x, y: (-y, x)
    ang = [math.radians(i) for i in range(361)]
    edge = [(min(PLATE_CENTRE_X + PLATE_RADIUS * math.cos(a), EDGE_AHEAD if FLAT_FRONT else 1e9),
             PLATE_RADIUS * math.sin(a)) for a in ang]
    ax.plot(*zip(*[P(*q) for q in edge]), ls="--", color="gray", label="top plate (CAD)")
    for x, y in standoff_holes:
        ax.add_patch(Circle(P(x, y), 5, color="red"))
    for s in (-1, 1):
        ax.add_patch(Circle(P(-PAIR_GAP, s * BACK_PAIR_SPACING / 2), 5, color="salmon"))
    ax.add_patch(Rectangle(P(BLOCK_X0, BLOCK_HALF_W), 2 * BLOCK_HALF_W, BLOCK_X1 - BLOCK_X0,
                           fill=True, alpha=.25, color="green", label="adapter"))
    for s in (-1, 1):
        y0 = min(s * FRONT_PAIR_SPACING / 2 + s * 12, s * BLOCK_HALF_W)
        ax.add_patch(Rectangle(P(-BAR_W / 2, max(s * FRONT_PAIR_SPACING / 2 + s * 12, s * BLOCK_HALF_W)),
                               abs(FRONT_PAIR_SPACING / 2 + 12 - BLOCK_HALF_W), BAR_W, alpha=.25, color="green"))
    ax.add_patch(Polygon([P(*p) for p in arm_outline], fill=False, color="tab:blue", label="SO-101 base"))
    for p in arm_holes:
        ax.add_patch(Circle(P(*p), 2.5, color="tab:blue"))
    for p in new_bolts:
        ax.add_patch(Circle(P(*p), 2.25, color="black"))
    ax.plot(*P(PAN_X, 0), "b+", ms=14, label="pan axis")
    ax.plot([], [], "o", color="red", label="existing front screws")
    ax.plot([], [], "o", color="black", label="new holes D1-D4")
    ax.annotate("FRONT", P(EDGE_AHEAD + 8, 0), ha="center")
    ax.set_aspect("equal"); ax.autoscale_view(); ax.set_xlim(-150, 150); ax.set_ylim(-150, 130)
    ax.grid(alpha=.3); ax.legend(loc="lower left", fontsize=8)
    ax.set_title("Top view (mm), origin = midpoint of the front top-plate screws")
    fig.tight_layout(); fig.savefig(HERE / "preview.png", dpi=90)


if __name__ == "__main__":
    write_scad_params()
    write_template()
    write_preview()
    print(f"pan axis {PAN_X:.1f} mm ahead of the front screw line; adapter x {BLOCK_X0:.1f}..{BLOCK_X1:.1f}, "
          f"y +-{BLOCK_HALF_W:.1f}")
    print("new holes:", ", ".join(f"D{i} ({x:.1f}, {y:.1f})" for i, (x, y) in enumerate(new_bolts, 1)))
    for c in checks():
        print("CHECK:", c)
