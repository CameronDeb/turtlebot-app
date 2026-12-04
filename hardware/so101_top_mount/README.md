# SO-101 on the TurtleBot 4 top plate (draft, 2026-11-30, not printed yet)

A printed adapter sits on the front of the top plate, above the OAK-D. The SO-101 base drops into a pocket in the
adapter and is held by its own 4 wing holes. The adapter is fixed to the plate in two ways:
- longer screws through it into the two **front standoffs**, so most of the load goes straight into the aluminium
  posts;
- 4 new **M4 bolts through drilled holes** in the plate, with washers and nuts underneath.

![top view](preview.png)

| File | What |
|---|---|
| `make_mount.py` | All the numbers. Change the MEASURE values at the top, then run `python make_mount.py`. |
| `so101_top_mount.scad` | The adapter. Open it in OpenSCAD, press F6, then File > Export > STL. It reads `params.scad`. |
| `drill_template.svg` | 1:1 drilling template. Print at 100 % and check the 50 mm ruler. |
| `so101_base_outline.csv` | The arm base outline and hole positions, measured from `Base_SO101.stl`. |

## Where the numbers come from
- **Arm base** (from the official STL, exact):
  - footprint 111 x 87 mm;
  - 4 through-holes Ø5.0 in 17.5 mm thick wings, counterbored ~Ø8.6 at the top;
  - front pair 63.5 mm apart, back pair 55.6 mm apart, 69.8 mm front to back;
  - pan axis 16 mm behind the front face, on the centre line.
- **Top plate** (TurtleBot 4 manual and CAD):
  - Ø270 mm with one flat edge (250 mm across the flat);
  - 4 M4 screws into 200 mm aluminium standoffs: one pair 181 mm apart, one pair 229 mm apart, 107 mm between the
    pairs;
  - re-fit with Loctite 222 at 25 N·cm.
- **Material:** the manual contradicts itself (HDPE on one page, acrylic on another).
- **Drilling guidance (manual):**
  - take the plate **off the robot first**, because drilling it in place can crack it;
  - clamp it to a bench and wear safety glasses;
  - start with a **Ø3 mm** hole and enlarge in steps (to 4.5 mm here).

## Measurements I need (calipers + tape; a phone photo of each helps)
1. **Front screw spacing:** centre to centre of the two top-plate screws nearest the camera, about 181 or 229 mm.
   → `FRONT_PAIR_SPACING`
2. **Flat edge:** is the plate's flat edge at the front or the back? → `FLAT_FRONT`
3. **Edge distance:** from the line joining those two front screws, straight forward to the plate's front edge.
   → `EDGE_AHEAD` (now a guess: 78 mm)
4. **Plate thickness and material:** acrylic is clear and brittle; HDPE is cloudy, waxy and bendy. This decides how
   gently to drill and how tight to do the nuts.
5. **Stock top-plate screw length** (so the longer ones are right). It should be about M4x8.
6. **Clearance under the front of the plate:** from the plate's underside down to the top of the OAK-D, and anything
   else under the four new hole spots (cables, the camera bracket). Nuts and washers need about 8 mm.
7. **Robot height to the top surface of the plate**, for the arm transform and the reach numbers below.
8. **SO-101 zero pose:** with the arm calibrated, which way does it point at pan = 0? The model assumes it points
   toward the base's flat front face (the end with the pan servo). If not, flip the base 180° in the pocket or fix
   the offset in software.

## Parts
- Printed adapter: PETG or ASA (not PLA, which creeps), 5 walls, 40 % gyroid, printed flat as modelled. About
  130 x 110 x 12 mm plus two arms to the standoffs.
- 4x M4 heat-set inserts (5.6 mm hole, 8 mm long; check your inserts' spec): under the arm's wing holes.
- 4x M4x20 socket head: arm base to adapter. Check that they don't bottom out in the inserts; about 15 mm of each
  screw is inside the wing.
- 2x M4x16 socket head: adapter into the front standoffs. Replaces the stock screws; check with measurement 5.
- 4x M4x20 socket head + 4x M4 nyloc nut + 4x **large washer** (Ø12 mm or bigger, under the plate): the new holes.
  Snug only. On acrylic, over-tightening cracks it.
- Loctite 222 on the standoff screws (25 N·cm).

## Steps
1. Send me measurements 1–4. I re-run `make_mount.py` and send back the STL and the template.
2. Print the template and the adapter (a PLA test print is fine for a fit check).
3. Remove the 4 top-plate screws (2.5 mm hex) and take the plate off. Tape the template on top: its red crosshairs go
   over the two front screw holes, with FRONT toward the front edge. Centre-punch D1–D4.
4. Drill D1–D4: Ø3 mm first, then Ø4.5 mm. Clamp the plate to a bench and back it with scrap wood. Deburr.
5. Re-fit the plate: rear screws as before, front screws through the adapter. Add the new bolts with the large
   washers and nuts underneath. Loctite on the standoff screws.
6. Heat-set the inserts, set the arm in the pocket, and do up its 4 screws.
7. Checks before using it:
   - the camera image is clear with the arm parked;
   - the plate doesn't flex when you push the arm around by hand;
   - the robot doesn't tip with the arm fully reached forward and to each side (robot stopped, someone holding it
     the first time);
   - it still docks with the arm parked.

## How this compares with the low front-corner design (`docs/context/arm_mount.md`)
That design followed Prof. Lee's Nov 18 rules: mount it **low**, use only the **existing M4 holes** (no drilling),
and make it **removable** and repeatable. This one goes against the first two, so **check with Prof. Lee before
drilling**.
- **Reach:** the shoulder-lift axis ends up about 0.47 m above the floor (plate ~0.35 m + 0.117 m). With ~0.41 m of
  arm, the gripper **can't pick from the floor**; it can reach roughly 0.1–0.6 m high in front of the robot, i.e.
  desk, shelf and table-top objects. Floor pickups need the low mount, or shorter standoffs. The manual allows down
  to 108 mm of camera clearance, but even then the shoulder is around 0.39 m.
- **Camera:** the arm is above and behind the camera's view while parked, so it doesn't block it. When reaching
  down in front of the robot, the gripper comes into view. That helps the final grasp.
- **Stability:** about 0.8 kg sits ~0.35 m higher than before. This is a rough check, not tested. With the robot
  stopped and the arm stretched forward holding 0.2 kg:
  - the tipping moment over the front caster is about a third of the restoring moment;
  - sideways it is about 40 %.

  It's fine while the robot is stopped (Prof. Lee's rule anyway). Keep the arm parked low and slow the acceleration
  if it nods when braking.
- **Removable and repeatable:** the adapter stays on the robot. The arm lifts off after undoing 4 screws and drops
  back into the pocket in the same spot, to within ~0.3 mm.
- **Power:** the arm still needs its own 12 V, ≥ 5 A battery (robot accessory power is 12 V @ 300 mA). On top, it
  can go on the rear half of the plate as a counterweight.

## Not checked
- I haven't rendered the OpenSCAD file here, because OpenSCAD isn't installed on this PC. The layout was checked in
  2D (`preview.png`). Open it in OpenSCAD and look before printing.
- The arm's forward direction (measurement 8) and the plate numbers (1–7) are assumptions until measured.
