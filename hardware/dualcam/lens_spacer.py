"""Spacers that go under the M12 lens holder of the dual camera module (ex-IR board), to raise the lens
(longer back focal length). Same footprint as the holder base: square frame + two screw ears.

Footprint from a pencil trace on mm paper and the board silkscreen (2026-12-03): base 14 x 14 mm, ears 4 mm wide,
18 mm between screw hole centres (caliper), M2 screws. Details: docs/DUALCAM.md.

Run:  python lens_spacer.py      (needs build123d; writes STEP and STL files to ./out)
"""
from pathlib import Path

from build123d import *

# Parameters (mm)
BASE = 14.0          # square base of the holder
WALL = 1.0           # frame wall (holder outline 14.0, cavity 12.0 on the board silkscreen)
HOLE_PITCH = 18.0    # between screw hole centres
HOLE = 2.1           # M2 screws; resin holes print about 0.1 undersized, so this comes out near 2.0
EAR_R = 2.1          # ear radius (holder: 2.0); parts sit close to the ears on the board
CORNER_R = 0.5       # outer corner radius
THICKS = (2.0, 3.0, 4.0)
# Locating collar on top: four corner brackets around the holder base, so the holder drops into a pocket.
FIT = 0.15           # clearance per side between holder base and collar
LIP = 1.0            # collar wall
LIP_H = 1.5          # collar height above the spacer top
EAR_GAP = 3.0        # collar stays this far from the ear centre line (holder ears are 2.0 wide each side)
GAP = 3.0            # between parts on the plate


def spacer(thick: float) -> Part:
    pocket = BASE + 2 * FIT
    outer = pocket + 2 * LIP
    over = (outer - BASE) / 2            # how far the collar stands out past the 14 mm footprint
    with BuildPart() as p:
        # body with the board footprint
        with BuildSketch():
            RectangleRounded(BASE, BASE, CORNER_R)
            for s in (-1, 1):
                with Locations((0, s * HOLE_PITCH / 2)):
                    Circle(EAR_R)
                with Locations((0, s * (BASE / 2 + HOLE_PITCH / 2) / 2)):
                    Rectangle(2 * EAR_R, HOLE_PITCH / 2 - BASE / 2 + 0.01)
        extrude(amount=thick)
        # widening under the collar: 45 degree underside, starts `over` below the top (clears board parts)
        with BuildPart(mode=Mode.PRIVATE) as wedge:
            with Locations((0, 0, thick - over)):
                Box(outer, outer, over, align=(Align.CENTER, Align.CENTER, Align.MIN))
            low = wedge.faces().sort_by(Axis.Z)[0].edges()
            chamfer(low, length=over - 0.05)
        # collar walls
        with BuildPart(mode=Mode.PRIVATE) as collar:
            with BuildSketch(Plane.XY.offset(thick)):
                Rectangle(outer, outer)
                Rectangle(pocket, pocket, mode=Mode.SUBTRACT)
            extrude(amount=LIP_H)
        add(wedge.part)
        add(collar.part)
        # free the ear zones on both ear sides (above the body only where the collar/wedge were added)
        for s in (-1, 1):
            with Locations((0, s * (BASE / 2 + over), thick - over)):
                Box(2 * EAR_GAP, 2 * over, over + LIP_H, align=(Align.CENTER, Align.CENTER, Align.MIN),
                    mode=Mode.SUBTRACT)
        # the cut above also removed body material between z=thick-over and thick near the ears: put it back
        with BuildSketch(Plane.XY.offset(thick - over)):
            RectangleRounded(BASE, BASE, CORNER_R)
            for s in (-1, 1):
                with Locations((0, s * HOLE_PITCH / 2)):
                    Circle(EAR_R)
                with Locations((0, s * (BASE / 2 + HOLE_PITCH / 2) / 2)):
                    Rectangle(2 * EAR_R, HOLE_PITCH / 2 - BASE / 2 + 0.01)
        extrude(amount=over)
        # light opening and screw holes, through everything
        with BuildSketch():
            Rectangle(BASE - 2 * WALL, BASE - 2 * WALL)
            with Locations((0, HOLE_PITCH / 2), (0, -HOLE_PITCH / 2)):
                Circle(HOLE / 2)
        extrude(amount=thick + LIP_H, mode=Mode.SUBTRACT)
    return p.part


out = Path(__file__).resolve().parent / "out"
out.mkdir(exist_ok=True)
parts = []
for i, t in enumerate(THICKS):
    s = spacer(t)
    bb = s.bounding_box()
    cyl = s.faces().filter_by(GeomType.CYLINDER)
    holes = sorted({round(f.center().Y, 2) for f in cyl if abs(f.radius - HOLE / 2) < 1e-6})
    # checks: section areas at the board, at the seat and in the collar; pocket width across the collar
    def area(z):
        return sum(f.area for f in (s & Plane.XY.offset(z)).faces()) if False else section(s, Plane.XY.offset(z)).area
    print(f"   area z=0.3: {area(0.3):.1f}  z={t - 0.1:g}: {area(t - 0.1):.1f}  z={t + 1:g}: {area(t + 1.0):.1f} mm2; "
          f"solids={len(s.solids())}")
    print(f"t={t}: valid={s.is_valid} vol={s.volume:.1f} mm3 bbox={bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} "
          f"holes_y={holes} pitch={holes[-1] - holes[0]:.2f} opening={BASE - 2 * WALL:.1f}")
    export_step(s, str(out / f"lens_spacer_{t:g}mm.step"))
    export_stl(s, str(out / f"lens_spacer_{t:g}mm.stl"), tolerance=0.01, angular_tolerance=0.1)
    parts.append(Pos(i * (BASE + 2 * FIT + 2 * LIP + GAP), 0, 0) * s)

job = Compound(children=parts)
export_stl(job, str(out / "lens_spacers_2_3_4.stl"), tolerance=0.01, angular_tolerance=0.1)
bb = job.bounding_box()
print(f"job bbox={bb.size.X:.2f} x {bb.size.Y:.2f} x {bb.size.Z:.2f} mm")
