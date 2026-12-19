# Dual USB camera module: hardware, lens spacer and windscreen mount

A second camera option for the car: a cheap dual-lens USB module (one colour camera, one "IR B/W" camera
on the same board). The IR half was turned into a second colour camera by a firmware patch, and the colour half got a
narrower replacement lens;
this file records the mechanical side: every dimension that was measured, the printed parts made for it,
and what is still unchecked. State as of 2026-12-04.

| | State |
|---|---|
| Firmware: colour from the IR half | done, see [rts-ircam-colour](https://github.com/PiotrTopa/rts-ircam-colour) |
| Lens spacer under the M12 holder | printed, fits, focus reached |
| Windscreen mount (tray + glued base) | designed and sliced; not yet printed or tried in the car |
| Glare hood against windscreen reflections | design notes only (below) |
| Use by camerad / the stack | `camerad-uvc` (docs/ARCHITECTURE.md, "Alternative camera sources"): narrow camera as the stack's source on the reference phone since 2026-12-19, bench-verified; focal length and mount calibration still to measure; wide camera not consumed yet |

## Firmware and focusing

Everything about the firmware (dumping, the patch, writing it back, risk and recovery) lives in the separate
repository **[PiotrTopa/rts-ircam-colour](https://github.com/PiotrTopa/rts-ircam-colour)**. Its
`focus_preview.py` serves both cameras as a web page on port 8713 with a sharpness number per camera; it is
also the tool for aiming the mount. Give it the stable names, because the `/dev/videoN` numbers swap when
the cameras are replugged:
`./focus_preview.py /dev/v4l/by-id/usb-RGB_RGB_Camera_20221029-video-index0 /dev/v4l/by-id/usb-IR_IR_Camera_20220829-video-index0`.

Colour tuning on the patched camera is borrowed from the colour camera's firmware (another sensor), so it is
approximate.

## The module

Sold as "2MP 1080P 100° Dual Lens USB Camera Module AR0230 HDR" (seller model number L2105.K218RLSM).
Board marking `WSD-2720-V3.0`; the LED board is marked `WN-SM-LED4 3535`.

| | Colour camera | IR / B&W camera (now colour) |
|---|---|---|
| USB ID | `2ab8:a101` "RGB Camera" | `2ab8:c101` "IR Camera" |
| Sensor | not identified (listing says AR0230) | OV2735 (from the firmware) |
| Listing | 1/2.7", 3.0 µm pixels, 1920 x 1080, rolling shutter, FOV 100°, manual focus | same, 850 nm LEDs |
| Current (listing) | 80 mA | 270 mA (with LEDs) |

Each camera is its own USB 2.0 device with its own cable. MJPEG 1920x1080 / 1280x720 / 800x600 / 640x480 at
30 fps; uncompressed 1080p at 5 fps, 720p at 10 fps (from the listing). Listed operating temperature -20 to 70 °C.
Connector pins: 1 VCC 5 V, 2 DM, 3 DP, 4 GND (the listing's description column has D+ and D- swapped).

## Dimensions

All in millimetres. "Caliper" = measured on the module; "drawing" = the seller's dimension drawing (read from
a low-resolution screenshot); "photo" = scaled from a photo on millimetre paper, good to about ±0.3.

| Dimension | Value | Source |
|---|---|---|
| Main board | 80 x 16, 1.6 thick | drawing; thickness caliper |
| Corner mounting holes | 75 x 12 pattern (2.5 from the ends, 2 from the long edges), taken as M2 | caliper; diameter not measured |
| Standoff holes (LED board) | about 7.5 from each end, same 12 mm across | photo |
| Lens centres | 25 apart, each 12.5 from the board centre, on the board's centre line | drawing |
| LED board | 74 x 17, rounded ends, on brass standoffs | drawing |
| Board back to LED board front | 14.5 | caliper |
| Board back to the front of the taller (replacement) lens | 26.5, with the 4 mm lens spacer fitted | caliper |
| Tallest part behind the board | 5 | caliper |
| Lens holder screw holes | 18 between centres, in line with the board's long axis, M2 | caliper |
| Lens holder base | 14 x 14, two ears about 4 wide | photo (pencil trace) and board silkscreen |
| Holder cavity (inner silkscreen line) | 12 x 12 | photo |
| Side-view heights of the stock module | 1.6, 8.8 and 10.4 (what the last two refer to is not legible) | drawing |
| Stock lens barrel | Ø 14.75 | drawing |
| USB connectors | on the back, at one long edge; plugs go in from the edge and the wires leave past it, in the board plane. One spans about 0..8, the other about 22..30 from the board centre, both on the same side | photo |

Around the sensor: small capacitors sit inside the holder cavity up to about 0.3 from its walls, one capacitor
sits just outside one corner of the holder, and the flash chip (SO-8) is about 1 mm from one holder ear.
Standoff screw heads are on the back of the board next to the corner holes.

## Replacement lens

Fitted on the **colour camera** (2ab8:a101, stock firmware; confirmed 2026-12-04 by covering the lens), in
the stock holder on the **4 mm spacer**: "4K Starlight Lens
1/2.7 inch 8.0MP M12 Mount 6mm Fixed Aperture F1.6", bought as the bundle "With IRCUT" (the lens plus an
IR-cut switcher holder). Figures from the seller's data sheet:

| Item | Value |
|---|---|
| Focal length / aperture | 6.2 mm ±5 % / F1.6 ±10 %, fixed iris, manual focus |
| Mount | M12 x 0.5 |
| Back focal length | optical 5.51 ±0.2, mechanical 5.03 ±0.2 (in air) |
| Total length, front of lens to image plane | 22.24 ±0.2 |
| Barrel | Ø 14 |
| Image circle | Ø 7.5 max |
| Field of view | 1/2.7" 4:3: 51.8° H, 36.6° V, 65.6° D; 1/2.8" 16:9: 53.8° H, 29.3° V, 62.8° D; 1/2.9" 4:3: 47.6° / 32.8° / 59.4° |
| On this camera (16:9; sensor not identified, the listing says 1/2.7") | about 54° x 29°, 65° diagonal |
| Distortion / relative illumination / chief ray angle (1/2.7") | -17.1 % / 44 % / 12.1° |
| Entrance pupil ("viewpoint") | 16.3 to 16.6 in front of the image plane for image circles Ø 6.2 to 6.6 |
| Closest focus | 2 m |
| Construction | 1 glass + 4 plastic elements; the front element is plastic (wipe with alcohol sparingly) |
| IR-cut switcher holder from the bundle | body 15 x 15, 15 high, screw holes 2 x Ø 1.65 at 20 apart, switcher block 17.45 x 14 to one side (31.5 overall) |

The switcher holder's 20 mm hole pitch does not match the board's 18 mm, which is why the lens sits in the
stock holder on a spacer.

The patched (ex-IR) camera has a 100° lens with an IR-cut filter (its original IR band-pass lens is off;
most likely it carries the colour camera's original lens). Which physical lens went where is not recorded and
does not matter; what matters is the role of each camera.

**Which is which (for services consuming the cameras):**

| Role | Lens | USB device | Stable device name |
|---|---|---|---|
| Narrow (about 54° x 29°) | 6 mm Starlight + IR-cut, on the spacer | `2ab8:a101` "RGB Camera" | `/dev/v4l/by-id/usb-RGB_RGB_Camera_20221029-video-index0` |
| Wide (about 100°) | 100° M12 with IR-cut | `2ab8:c101` "IR Camera" (patched firmware) | `/dev/v4l/by-id/usb-IR_IR_Camera_20220829-video-index0` |

Feed each stream to the model input that expects its field of view; never select by `/dev/videoN`, those
numbers swap on replug.

An IR-cut filter is now glued in front of the replacement lens. With it the colour is neutral once the
spacer is blackened (see below).

## Lens spacer

The replacement lens needs a longer distance to the sensor than the stock holder gives, so a spacer goes
under the stock M12 holder. Source: [`hardware/dualcam/lens_spacer.py`](../hardware/dualcam/lens_spacer.py);
it builds three thicknesses, 2, 3 and 4 mm. The 4 mm one is the one in use.

| Feature | Value |
|---|---|
| Footprint on the board | 14 x 14 frame, wall 1.0, opening 12 x 12 (on the inner silkscreen line) |
| Ears | radius 2.1, screw holes Ø 2.1 nominal, 18.00 apart |
| Locating collar | four corner brackets on top, pocket 14.3 x 14.3 (0.15 clearance per side), wall 1.0, 1.5 high, open at the ears |
| Under the collar | the part widens to 16.3 only above the board parts: 45° underside starting 1.15 below the top |
| Lens height gained | exactly the spacer thickness; the collar only locates the holder |

* Holder screws must be longer by the spacer thickness.
* The light-grey resin is translucent at 4 mm: light enters through the spacer wall, reaches the sensor
  without passing the lens or the IR-cut filter, and gives a pink cast (red and near-IR pass the resin best)
  plus an even haze. Measured 2026-12-04 on the grey spacer: mid-tone R/G/B 181/155/177, 1st-percentile
  luma 134; after painting the spacer black (UV nail polish) 163/165/167 and 108, edge detail about double.
  Blacken every spacer (paint, black heat-shrink) or print it in an opaque resin.
* The collar overhangs the connector-side board edge by about 0.4 mm.

## Windscreen mount

Source: [`hardware/dualcam/dualcam_mount.py`](../hardware/dualcam/dualcam_mount.py). Two parts.

**Tray.** Open-front box, 91.4 x 21.8 x 22. The board sits on four corner blocks 5.5 above the floor and is
held by M2 screws through its corner holes. The walls end level with the LED board front, so both lenses
stand out and nothing is in their view. The wall on the connector side is cut away over 68 mm (centred) for
both plugs and their wires.

**Base.** Plate 99.9 x 26 x 3 glued to the glass, with two arms (4 thick, 16 wide) that straddle the tray.
Each tray end has an M3 pivot screw and, 9 mm from it, an M3 lock screw that runs in an arc slot of the arm.
The tray turns about the pivot (pitch); tightening the lock screws holds the angle. The pivot axis is 22 from
the glued face.

| Parameter | Value |
|---|---|
| Cavity | 80.6 x 17.8 (board ±0.3 lengthwise; width set by the 17 mm LED board + 0.4 per side) |
| Floor / side walls / end walls | 2.0 / 2.0 / 5.4 (end walls carry the hinge nuts: 1.4 + 2.6 slot + 1.4) |
| Room behind the board | 5.5 |
| Pivot axis | board centre line, 4 in front of the board back |
| Lock screw on the tray | 9 from the pivot, on the side away from the glass and towards the back |
| Arc slot | ±20° around the position for glass at 35° from horizontal: glass angles about 15° to 55° with the camera level |
| Arm to tray gap | 0.25 per side |
| Clearances | M2 Ø 2.4, M3 Ø 3.4; nut pockets M2 4.4 across flats x 1.9, M3 5.9 x 2.6 |

Hardware (no threaded inserts anywhere, plain screws and DIN 934 nuts in printed pockets):

| Where | Parts |
|---|---|
| Board to tray | 4 x M2x10 + M2 nuts; hex pockets on the back of the tray |
| Pivot | 2 x M3x8 or x10 + M3 nuts; the nut drops into a slot from the front rim |
| Lock | 2 x M3x8 or x10 + M3 nuts + washers (the slot is 3.4 wide); the nut slides in from the tray's underside |

Mounting and aiming: the connector edge faces the glass. Glue the plate to the glass, open the live preview,
tilt the tray until the horizon sits right, tighten the four M3 screws. The cables leave on the glass side,
turn back under the plate and run along the glass to the headliner; there is about 16 mm between the board
edge and the plate at a 25° glass angle, more at steeper angles. If this orientation gives an upside-down
picture, rotate it in software.

Lens to glass, camera level, taller lens Ø 14: 6.1 mm at a 25° glass, 3.4 at 35°, 1.1 at 45°.
Tray corners swing on a 15.8 radius; the plate underside is 19 from the pivot.

Not checked:

* corner hole diameter (taken as M2), and screwdriver access to the corner screws past the LED board ends;
* the windscreen angle of the car and the mounting spot;
* resin on a windscreen in summer: softening and creep are unknown for the resin used. Treat the first print
  as a test over a warm day;
* whether friction alone holds the angle on rough roads (a drop of glue on the arms after aiming is the fallback).

## Glare hood (not built)

Dashboard reflections reach the lens by bouncing off the glass in front of it. The cure is a matte-black hood
that is itself glued to the glass: a frame around the patch of glass the cameras look through, with a floor
from under the lenses forward to the glass. It would replace the flat base plate; the tray would pivot behind
an opening in its back wall, and that wall would also mask the LED board.

* Size depends strongly on the glass angle, so that angle has to be measured first (a phone inclinometer on
  the glass is enough). Estimate for a 30° glass with the lens centres 12 mm from it: the floor reaches about
  45 mm forward to keep the view clear down to 15° below level, about 65 mm for 20°. Below that the camera
  sees the hood floor.
* With the 100° stock lens and both cameras, the front of the hood is about 130 mm wide: wider than the
  printer's plate, so it prints on its side or in two halves.
* For the camera with the 6 mm lens alone the hood is small: its view is about 54° x 29°, so the lowest ray is
  only about 15° below level and the width at 45 mm is about 60 mm.
* The inside has to be matte: black velvet or flock, or matte paint, and sawtooth ridges on the floor facing
  the lenses. A felt or foam strip on the rim takes up the curve of the glass.

## Printing

Printed on an Anycubic Photon Ultra (DLP resin, 102.4 x 57.6 mm plate, 0.05 mm layers), both jobs flat on
the plate without supports.

| Job | Size on the plate | Time | Resin |
|---|---|---|---|
| Three spacers | 54.9 x 22.2 x 5.5 | about 24 min | 1 ml |
| Tray + base | 99.9 x 50.8 x 36 | about 2 h | 23 ml |

Design choices that come from the printer, to keep when changing the parts:

* The base is 99.9 mm long: 1.2 mm from each edge of the plate. Longer arms or thicker end walls do not fit flat.
* The lock slot is on the far side of the pivot from the plate. Between pivot and plate it prints with an
  unsupported tongue of material hanging into the slot.
* The underside of the spacer collar is 45° and prints without supports; switch automatic supports off for
  that job.
* Small holes come out about 0.1 mm undersized: the spacer's Ø 2.1 prints near 2.0.
* The cable opening of the tray is symmetric so that a left-right mirrored print still fits (mirroring of
  this printer setup was not verified).

## Files

| File | What |
|---|---|
| `hardware/dualcam/lens_spacer.py` | the spacers; parameters at the top |
| `hardware/dualcam/dualcam_mount.py` | tray and base; parameters at the top; prints hole positions and clearances as a check |

Both are [build123d](https://github.com/gumyr/build123d) scripts: `python <file>` writes STEP and STL files
to `hardware/dualcam/out/` (not committed).
