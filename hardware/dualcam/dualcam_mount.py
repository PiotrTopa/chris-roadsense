"""Windscreen mount for the dual USB camera module (80 x 16 mm board + LED board on standoffs).

Two parts, one print job:
  tray  - open-front tray; the main board is screwed in through its four corner holes (75 x 12 mm).
  base  - plate glued to the windscreen, with two arms (a yoke). Each end of the tray has an M3 pivot screw
          and an M3 lock screw running in an arc slot of the arm (9 mm from the pivot), both into captive nuts.
          The tray turns about the pivot (pitch); aim with the live picture, then tighten all four screws.
          No heat-set inserts anywhere: M2 screws + nuts for the board, M3 screws + nuts for the hinge.

Measured with a caliper 2026-12-03: holes 75 x 12; board 1.6 thick; 5 mm of parts behind the board;
board back to LED board front 14.5; board back to the front of the taller lens 26.5.
From the seller drawing: board 80 x 16, LED board 74 x 17. Connector positions from a photo.
Details, hardware list and open points: docs/DUALCAM.md.

Tray frame: X = long axis, Y = short axis (+Y = connector edge, towards the glass), Z = optical axis, floor at Z=0.
Run:  python dualcam_mount.py    (needs build123d; writes STEP and STL files to ./out)
"""
from pathlib import Path

from build123d import *

# ---- parameters (mm)
PCB_L, PCB_W, PCB_T = 80.0, 16.0, 1.6
HOLE_L, HOLE_W = 75.0, 12.0      # corner hole pattern
LED_W = 17.0                     # LED board is wider than the main board
BACK = 5.5                       # room behind the board (5 measured + 0.5)
STACK = 14.5                     # board back to LED board front: the walls end here
FLOOR, WALL, END = 2.0, 2.0, 5.4 # end walls are thick: they carry the hinge nuts (1.4 skin + 2.6 slot + 1.4)
CL_L, CL_W = 0.3, 0.4            # clearance per side: board ends / LED board sides
SCREW = 2.4                      # M2 clearance (as in the seatwarmer case)
NUT_AF, NUT_T = 4.4, 1.9         # DIN 934 M2 pocket
BLOCK = 2.0                      # corner support reaches this far inward from the hole centre
CABLE_X = (-34.0, 34.0)          # opening in the +Y wall for the connectors (they sit at X -2..32); symmetric, so a mirrored print still fits
PIVOT_Z_ABOVE_BACK = 4.0         # pivot axis above the board back
# base
M3 = 3.4                         # M3 clearance
M3_AF, M3_NUT_T = 5.9, 2.6       # DIN 934 M3 nut slot (nut 5.5 AF x 2.4)
SKIN = 1.4                       # end wall material outside the nut slots
LOCK_R = 9.0                     # lock screw distance from the pivot
LOCK_MID = 35.0                  # glass angle (from horizontal) at which the lock screw sits mid-slot
LOCK_RANGE = 20.0                # slot covers LOCK_MID +- this many degrees
GAP = 0.25                       # arm to tray, per side
ARM_T, ARM_W = 4.0, 16.0
PLATE_T = 3.0
PIVOT_D = 22.0                   # pivot axis to the glued face
PLATE_Y = (-16.0, 10.0)          # plate extent along the glass, relative to the pivot (+ = towards the lenses)

in_l, in_w = PCB_L / 2 + CL_L, LED_W / 2 + CL_W          # cavity half sizes
out_l, out_w = in_l + END, in_w + WALL
z_back = FLOOR + BACK                                     # board back
z_top = z_back + STACK
z_piv = z_back + PIVOT_Z_ABOVE_BACK
A = (Align.CENTER, Align.CENTER, Align.MIN)
import math
# The lock screw sits on the far side of the pivot from the glass (an arc slot between pivot and plate
# would print with an unsupported tongue hanging into it).
LOCK_Y = -LOCK_R * math.cos(math.radians(LOCK_MID))         # tray frame: away from the glass
LOCK_Z = z_piv - LOCK_R * math.sin(math.radians(LOCK_MID))  # and towards the back


def tray() -> Part:
    p = Box(2 * out_l, 2 * out_w, z_top, align=A)
    p -= Pos(0, 0, FLOOR) * Box(2 * in_l, 2 * in_w, z_top, align=A)
    for sx in (-1, 1):
        for sy in (-1, 1):
            hx, hy = sx * HOLE_L / 2, sy * HOLE_W / 2
            x0, y0 = HOLE_L / 2 - BLOCK, HOLE_W / 2 - BLOCK
            p += Pos(sx * (x0 + in_l) / 2, sy * (y0 + in_w) / 2, FLOOR) * Box(in_l - x0, in_w - y0, BACK, align=A)
            p -= Pos(hx, hy, 0) * Cylinder(SCREW / 2, z_back, align=A)
            p -= Pos(hx, hy, 0) * extrude(RegularPolygon(NUT_AF / 2, 6, major_radius=False), NUT_T)
        # hinge: M3 pivot at (Y=0, z_piv) and M3 lock screw LOCK_R away, towards the glass and the front
        xm = sx * (in_l + out_l) / 2
        xs = sx * (out_l - SKIN - M3_NUT_T / 2)
        p -= Pos(xm, 0, z_piv) * Rot(0, 90, 0) * Cylinder(M3 / 2, END + 1)
        p -= Pos(xm, LOCK_Y, LOCK_Z) * Rot(0, 90, 0) * Cylinder(M3 / 2, END + 1)
        # pivot nut slot: opens at the front rim (top of the print)
        z_lo = z_piv - M3_AF / 2
        p -= Pos(xs, 0, z_lo) * Box(M3_NUT_T, M3_AF, z_top - z_lo + 1, align=A)
        # lock nut slot: opens on the -Y face
        y_hi = LOCK_Y + M3_AF / 2
        p -= Pos(xs, (y_hi - out_w - 1) / 2, LOCK_Z) * Box(M3_NUT_T, y_hi + out_w + 1, M3_AF)
    cx0, cx1 = CABLE_X
    p -= Pos((cx0 + cx1) / 2, in_w + WALL / 2, FLOOR) * Box(cx1 - cx0, WALL + 1, z_top, align=A)
    return p


def base() -> Part:
    arm_in = out_l + GAP
    half = arm_in + ARM_T
    y0, y1 = PLATE_Y
    p = Pos(0, (y0 + y1) / 2, 0) * Box(2 * half, y1 - y0, PLATE_T, align=A)
    for sx in (-1, 1):
        xa = sx * (arm_in + ARM_T / 2)
        z_cap = PIVOT_D + LOCK_R - 3.0
        p += Pos(xa, 0, 0) * Box(ARM_T, ARM_W, z_cap, align=A)
        p += Pos(xa, 0, z_cap) * Rot(0, 90, 0) * Cylinder(ARM_W / 2, ARM_T)
        p -= Pos(xa, 0, PIVOT_D) * Rot(0, 90, 0) * Cylinder(M3 / 2, ARM_T + 1)
        # arc slot for the lock screw, centred on the arm, LOCK_R beyond the pivot (away from the plate)
        n = int(LOCK_RANGE)
        for i in range(-n, n + 1):
            a = math.radians(i * LOCK_RANGE / n)
            p -= Pos(xa, LOCK_R * math.sin(a), PIVOT_D + LOCK_R * math.cos(a)) * Rot(0, 90, 0) * Cylinder(M3 / 2, ARM_T + 1)
    return p


out = Path(__file__).resolve().parent / "out"
out.mkdir(exist_ok=True)
t, b = tray(), base()
for name, s in (("dualcam_tray", t), ("dualcam_base", b)):
    bb = s.bounding_box()
    print(f"{name}: valid={s.is_valid} solids={len(s.solids())} vol={s.volume / 1000:.2f} cm3 "
          f"bbox={bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f}")
    export_step(s, str(out / f"{name}.step"))
    export_stl(s, str(out / f"{name}.stl"), tolerance=0.01, angular_tolerance=0.1)
# checks
res = set()
for f in t.faces().filter_by(GeomType.CYLINDER):
    bb = f.bounding_box(); c = bb.center()
    if abs(f.radius - SCREW / 2) < 1e-6:
        res.add(("M2", round(c.X, 2), round(c.Y, 2)))
    elif abs(f.radius - M3 / 2) < 1e-6:
        res.add(("M3", round(c.Y, 2), round(c.Z, 2)))
print("tray holes:", sorted(res))
print(f"lock screw on tray: Y={LOCK_Y:.2f} Z={LOCK_Z:.2f}; floor side left {LOCK_Z - M3_AF / 2:.2f}, "
      f"between nut slots {-LOCK_Y - M3_AF:.2f}")
print(f"cavity {2 * in_l:.1f} x {2 * in_w:.1f}, board back at z={z_back}, wall top z={z_top}, pivot z={z_piv}")
print(f"arms inside {2 * (out_l + GAP):.1f} vs tray {2 * out_l:.1f}; swing radius of tray corners "
      f"{max(((z_piv) ** 2 + out_w ** 2) ** .5, ((z_top - z_piv) ** 2 + out_w ** 2) ** .5):.1f} "
      f"vs plate underside at {PIVOT_D - PLATE_T:.1f}")
# job: tray and base side by side on the plate
bb_t, bb_b = t.bounding_box(), b.bounding_box()
job = Compound(children=[Pos(0, -bb_t.max.Y - 1.5, 0) * t, Pos(0, -bb_b.min.Y + 1.5, 0) * b])
jb = job.bounding_box()
print(f"job bbox={jb.size.X:.2f} x {jb.size.Y:.2f} x {jb.size.Z:.2f} (plate 102.4 x 57.6)")
export_stl(job, str(out / "dualcam_mount_job.stl"), tolerance=0.01, angular_tolerance=0.1)
