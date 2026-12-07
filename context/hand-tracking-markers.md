# Hand tracking with colored markers

**Position control (INFO1) works with the wrist band**: each camera estimates
the band center from the colors it sees, and the arm follows it with
`DEMO=track`. See
[camera-to-arm tracking](dual-board-debug.md#camera-to-arm-tracking-over-xbee).

**Hand orientation is implemented** (December 5, 2026; not yet run on the
boards). Five balls around the wrist give forearm roll for servo 2. Two balls at
the middle finger's knuckle, one above and one below, give hand pitch for
servo 3. **c** calibrates them after the camera points, **o** alone; see
[hand orientation](dual-board-debug.md#hand-orientation-servo-2-roll-servo-3-pitch)
for the steps. This replaces the November 30 plan of four wrist balls, two
knuckle patches and an optional fifth wrist ball.

## Current colors — confirmed December 1, 2026

| S1 | S2 | S3 | S4 | S5 | S6 | S7 |
| --- | --- | --- | --- | --- | --- | --- |
| Red | Orange | Yellow | Green | Cyan | Blue | Violet |

The band now uses S1, S2, S3, S4 and S6 (`TRACK_COLORS` in `camera/Makefile`);
S5 and S7 are the knuckle balls. Some background is detected as green or blue;
see [fixing false colors](dual-board-debug.md#fixing-false-green-or-blue).

## Markers

| Marker | Where | Used for |
| --- | --- | --- |
| Wrist 1–5 | Evenly around the wrist band, 72° apart | Position (band center) and roll (servo 2) |
| Joint, top | Back of the hand, on the middle finger's knuckle | Pitch (servo 3) |
| Joint, bottom | Palm side, directly below the top ball | Pitch (servo 3) |

**Why two joint balls.** At most hand angles a camera sees only one side of the
knuckle: the back of the hand when the palm is down, the palm when it turns up
or toward a camera. With a ball on each side, at least one is usually in view,
and pitch can be calculated from either.

**The knuckle** is where the middle finger meets the hand (confirmed December 5,
2026). Keep both balls on the knuckle itself, not on the finger: bending the
finger would move them, and the pitch calculation would read that as the whole
hand tilting.

**Colors.** Seven markers use all seven signatures, one color each. So the
cameras know which marker they see and can match the same marker in both images.
The defaults in `camera/Makefile`:

| Wrist balls (`TRACK_COLORS`) | Knuckle, top (`TRACK_KNUCKLE_TOP`) | Knuckle, bottom (`TRACK_KNUCKLE_BOTTOM`) |
| --- | --- | --- |
| S1 red, S2 orange, S3 yellow, S4 green, S6 blue | S5 cyan | S7 violet |

The order of the wrist balls around the band does not matter: orientation
calibration learns where each one sits. When placing and choosing colors:

- Going around the wrist, neighbors should differ strongly in hue, so that
  touching balls are not confused. Red–orange is a poor pair of neighbors; one
  order that works with these five is red, green, orange, blue, yellow.
- The two knuckle balls are about 3 cm apart, so their colors must also be easy
  to tell apart. Test cyan against violet, and both against the bare hand, in
  PixyMon. Keep skin-like reds and oranges off the knuckle balls.
- A knuckle color must not be a band color: the build stops if it is. Otherwise
  the knuckle balls would pull the band center toward the fingers.
- Prefer saturated felt pom-poms or foam over dyed cotton, which tends to be
  pale. Teach and test the colors under the demo lighting, on both cameras.
- To track the position only, set both knuckle colors to `none`: roll and pitch
  are then off, **c** calibrates the points only, and there is no **o**.

**Size.** The cameras sit about 600 mm from the hand (`TRACK_DIST_A_MM`,
`TRACK_DIST_B_MM`). At that distance a 2 cm ball is about 9 pixels wide and a
1.5 cm ball about 7, above the 4-pixel minimum (`TRACK_MIN_SIZE_PX`). The joint
balls must be small enough to stay on the joint, so about 1.5–2 cm.

**Objects per camera.** Seven markers plus any background objects of the same
colors must fit in `PIXY_MAX_BLOCKS` (15 per camera). PixyMon's Max blocks
settings also limit this.

## How it works

The code is in `camera/source/hand_orient.c` (the angles and the fit) and
`camera/source/hand_track.c` (locating the balls, the poses and following). It
needs the camera calibration, which gives each camera a model from arm
millimeters to pixels.

**Locating each ball.** Each camera reports where it sees each color near the
band. A ball both cameras see is located from both (`track_triangulate`). A ball
only one camera sees is placed on that camera's line of sight at the ball's
distance from the band center (`track_on_sphere`). The distances (band center to
the wrist balls, to the top and to the bottom knuckle ball) are learned during
orientation calibration from the times both cameras saw the ball, and saved. So
after that, each ball needs to face only one camera, which is the point of having
a ball on each side of the knuckle.

**Roll (servo 2).** Looking forward along the arm (+x), each wrist ball's angle
around the band center, from straight up. Calibration learns each ball's angle
with the palm down and how far the angles move per degree the arm's hand turns
(the gain: about 1, or about −1 if you mirror the arm). Each ball in view then
gives a roll; with three or more, the middle one is used, so one misread ball
does not move it.

**Pitch (servo 3).** The angle above horizontal of the line from the band center
to a knuckle ball. Calibration learns each knuckle ball's angle with the hand
level (the top one is a little above the line to the knuckle, the bottom one a
little below) and the gain. Turning the hand moves the two balls around the
knuckle: palm down the top one is above it, turned 90° beside it, palm up below
it. The measured roll corrects for that. With both balls in view, the two
results are averaged.

**On the arm.** The packet (`library/track_packet.h`, now 11 bytes) carries roll
and pitch in tenths of a degree, each with a flag bit when it was measured. The
arm keeps the last ones while they are left out. The robotic hand is mounted
with its palm parallel to servo 2's axis, so palm down is the level hand, servo 2
turns it like a forearm and servo 3 tilts it like a wrist (see
[mounting the robotic hand](dual-board-debug.md#hand-orientation-servo-2-roll-servo-3-pitch)).
The arm adds roll to servo 2's palm-down position and pitch to servo 3's level
angle (`kin_solve_hand` in `modules/kinematics.c`), limited to each servo's
range, at the joint speed limit (`ARM_SPEED_DEG_S`). Changes under 2° are ignored. Servo 2's palm-down position
(0°) is at the end of its travel, so it turns only one way, up to about 236°.
Only the forward hand orientation is turned and tilted; the backward one stays
level and palm down.

## Lost markers

Each value keeps working with what is visible, and holds its last value
otherwise. The arm never jumps when markers come back: it moves at the speed
limit.

| Visible | Position | Roll | Pitch |
| --- | --- | --- | --- |
| Both cameras see the band, a wrist ball and a knuckle ball (each by at least one camera) | Measured | Measured | Measured |
| Both cameras see the band, no knuckle ball | Measured | Measured | Hold |
| Both cameras see the band, no wrist ball | Measured | Hold | Measured |
| Only one camera sees the band | Hold | Hold | Hold |

## Camera placement

The Pixy2 field of view is about 60° horizontal by 40° vertical: about 0.7 m of
height at 1 m and 1.1 m at 1.5 m. Place the cameras at roughly right angles, for
example one facing the user and one from the side. **Mount both above hand
height, looking slightly down**, so that with the palm down both see the top
knuckle ball and the upper wrist balls. A camera below the hand sees the palm
side while the other sees the back: at the first orientation pose no knuckle
ball is then in both views, and the distances cannot be learned. After moving a
camera, calibrate again.

## Next steps

1. Build the five-ball band and put the two balls on the middle finger's
   knuckle, in the default colors (or change the Makefile). Teach S1–S7 on both
   cameras.
2. Mount both cameras above hand height. Check in the camera terminal that the
   band and the top knuckle ball (`top` after a camera's colors) are seen.
3. Press **c**: the 18 points, then the 8 hand poses. Or **o** for the poses
   alone, keeping the camera calibration. Use `scripts/camera-terminal.py` so
   both lines are saved.
4. Follow and check the `roll` and `pitch` on the status line by hand before
   relying on the arm's servo 2 and 3.
