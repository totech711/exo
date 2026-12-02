# Hand tracking with colored markers

Plan agreed by the team on November 30, 2026. **Position control (INFO1) now uses
the wrist band** (all seven colors by default): each camera estimates the band center from any
colors it sees, and the arm follows it with `DEMO=track`. See
[camera-to-arm tracking](dual-board-debug.md#camera-to-arm-tracking-over-xbee).
This does not use the per-ball triangulation below. Roll and pitch are not
implemented.

## Current colors — confirmed December 1, 2026

| S1 | S2 | S3 | S4 | S5 | S6 | S7 |
| --- | --- | --- | --- | --- | --- | --- |
| Red | Orange | Yellow | Green | Cyan | Blue | Violet |

**These replace the signature numbers in the original plan below.** Where each
color sits on the band has not been recorded. Some background is detected as green
or blue; see [fixing false colors](dual-board-debug.md#fixing-false-green-or-blue).

## Goal

Two Pixy2 cameras watch colored markers on the user's glove and derive three
values for the robotic arm:

| Value | Robot output | Source markers |
| --- | --- | --- |
| Hand position (x, y, z) | IK target for the wrist axis (servos 6, 5, 4) | Wrist band |
| Forearm roll | Servo 2 rotation | Wrist band (knuckle patches as backup) |
| Wrist pitch | Servo 3, as an offset from the current auto-level angle | Wrist band and knuckle patches |

## Markers and color signatures

A Pixy2 stores up to 7 taught color signatures (S1–S7) per camera. Colors are
taught on each camera with PixyMon and saved in that camera's flash; they are
not defined in our code. Teach the same assignment on both cameras.

Every marker has its own color, so the firmware knows which marker it is
seeing and can match the same marker across both cameras.

Original plan (signature numbers are out of date):

| Marker | Location | Color | Signature |
| --- | --- | --- | --- |
| Wrist 1 | Back of wrist (top) | Yellow | S1 |
| Wrist 2 | Thumb side | Blue | S2 |
| Wrist 3 | Palm side | Green | S3 |
| Wrist 4 | Pinky side | Magenta / hot pink | S4 |
| Knuckles, back | One patch across the back of the knuckles | Cyan | S5 |
| Knuckles, palm | One small flat patch on the palm-side knuckles | Red | S6 |
| Spare | Optional fifth wrist ball (see below) | Orange or violet | S7 |

- Wrist balls are evenly spaced around the band; going around, neighbors differ
  strongly in hue so touching balls are not confused.
- Each knuckle patch is a single blob, so it uses one object slot per camera.
  Separate balls of the same color must touch to read as one blob.
  `PIXY_MAX_BLOCKS` (15 objects per camera) must cover all visible markers and any
  background objects of listed colors. PixyMon's Max blocks settings also limit this.
- Knuckle patches sit on the knuckles themselves, not on the finger segments,
  so gripping does not move them.
- Avoid colors near skin tone. Red on the palm is the main risk: test it against
  the bare hand in PixyMon. If it matches skin, use a deeper red/crimson, or
  reuse a wrist color and tell it apart by position (it is always about 8 cm
  farther along the hand than the wrist center).
- Prefer saturated felt pom-poms or foam over dyed cotton, which tends to be
  pale. Teach and test colors under the demo lighting.

### Optional fifth wrist ball (S7)

Added only if testing shows roll is too noisy or drops out at some angles.
Roll is computed continuously, so the extra ball adds redundancy (usually three
wrist balls in view instead of two), not finer steps. The seventh hue (orange or
violet) is the hardest to separate from its neighbors and leaves no spare
signature, so check it against red/yellow (orange) or blue/magenta (violet) first.
If added, the wrist order becomes yellow, blue, orange, green (palm side),
magenta.

## Computing each value

**Position.** Each camera reports 2D pixel centers (x 0–315, y 0–207). Place the
cameras at roughly right angles (for example one facing the user, one from the
side). Calibrate the pixel-to-mm mapping by holding a marker at 10–20 measured
points and fitting, since the pixel scale depends on distance from each camera.
Triangulate each wrist ball that both cameras see and fit the band center.
Averaging only the visible balls biases the center toward the camera by up to
the wrist radius (2–3 cm). The human range of motion is scaled and clamped to
the arm's reach (type `?` in the arm terminal for limits).

**Roll (servo 2).** Seen face-on, the wrist balls form a circle; roll is the
angle of a known color around the circle's center. Seen from the side, each
ball's sideways image offset is about `R * sin(ball angle - roll)`; two visible
balls solve for roll. When both knuckle patches are visible, the line from the
palm patch to the back patch gives the hand's palm direction and a second roll
estimate. Human forearm roll is about ±80°; clamp it to servo 2's range.

**Pitch (servo 3).** Do not use the apparent wrist-to-knuckle distance in one
camera: bending up and down look the same, and distance and roll also change it.
Instead triangulate the knuckle center in 3D and take the elevation angle of the
wrist-to-knuckle line. That is pitch relative to horizontal, which becomes an
offset from the existing auto-level wrist angle (`wrist = -(shoulder + elbow)`).
If only one knuckle patch is visible, correct for half the hand's thickness
(about 1.5 cm) using the roll estimate. If both are visible, use their midpoint.

## Lost markers

Each value keeps working with partial visibility and holds its last value
otherwise. The arm must never jump when markers return; limit target change per
update, as the IK code already limits joint speed with `ARM_SPEED_DEG_S`.

| Visible | Position | Roll | Pitch |
| --- | --- | --- | --- |
| Both cameras see wrist and knuckles | Full 3D | Measured | Measured |
| Both see at least one wrist ball, no knuckles | Full 3D | Measured if one camera sees 2+ wrist balls | Hold |
| Only one camera sees the wrist | Update the two axes it sees; keep last depth | From that camera if 2+ balls | Hold |
| Neither camera sees anything | Hold | Hold | Hold |
| Nothing for more than about 0.5 s | Hold and signal "tracking lost" (status LED) | Hold | Hold |

## Camera placement

The Pixy2 field of view is about 60° horizontal by 40° vertical: about 0.7 m of
height at 1 m and 1.1 m at 1.5 m. A 2.5 cm ball is about 7 pixels wide at 1 m
and 3–4 pixels at 2 m, so keep the user within about 1–1.5 m or use larger balls.
Mount each camera at about the middle of the expected hand-height range (around
chest height for a standing user) so it does not look up at the palm. Mark the
tracked area on the floor or a frame.

## Next steps

1. Build the four-ball wrist band and both knuckle patches.
2. Teach S1–S6 on both cameras in PixyMon. Confirm no signature is mistaken for
   another or for skin.
3. Move the band through the intended workspace while watching the camera
   board's serial output; adjust camera placement until each camera keeps the
   markers in view.
4. Implement position, roll and pitch on the camera board and send them in the
   packet to the arm. Position works with the wrist band
   (`camera/source/hand_track.c`), assuming ideal camera placement; calibrate the
   cameras once their placement is fixed.
5. Change the arm IK code to accept roll (servo 2) and a pitch offset (servo 3);
   currently servo 2 only switches between two palm-down positions and servo 3
   always levels the hand.
6. Add the fifth wrist ball (S7) only if roll tracking needs it.
