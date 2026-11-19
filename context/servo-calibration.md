# Measured arm servo calibration — November 18, 2026

Measurements and coordinate definitions supplied by the team. Input means raw
servo position units, not PWM time. Angles below are physical degrees in the
team's convention. Servo 3 input 945 was explicitly confirmed as its maximum
permitted position; servo 5 is limited to 140–840.

## Coordinate frame and target

- The origin's X/Y position is the center of servo 6's rotation axis. Its Z
  height is the center of servo 5's rotation axis. The two-link implementation
  assumes servo 5's pivot lies on servo 6's vertical axis; a horizontal offset
  would require an additional measured geometry parameter.
- +X is the upper-arm direction with servo 6 at 500 and servo 5 at 840.
  Servo 6 at 500 and servo 5 at 140 points the upper arm toward −X.
- +Y is 90° counterclockwise from +X when viewed from above. Increasing servo
  6 input increases that azimuth. +Z is upward, along the upper arm when servo
  5 is at 500.
- The XYZ target is the center of servo 3's wrist axis, not the hand tip.
  The shoulder-to-elbow link is 100 mm; the elbow-to-wrist link is 95 mm.
- `r` is the origin-to-wrist distance. `theta` is its horizontal azimuth and
  `phi` its elevation above horizontal. `phi` depends on both shoulder and
  elbow; it is not generally servo 5's joint angle. The shoulder-to-wrist line
  is the triangle's third side, which need not be its longest side.

## Joint-angle conventions

| ID | Name | Zero angle | Positive angle |
| --- | --- | --- | --- |
| 6 | Base | Upper arm faces +X when shoulder is 0° | CCW about +Z, from +X toward +Y |
| 5 | Shoulder | Upper arm horizontal in the base's forward direction | Raises upper arm toward +Z; 90° is vertical, 180° points backward |
| 4 | Elbow | Forearm aligned with upper arm | Raises forearm relative to upper arm, increasing wrist elevation with other joints fixed |
| 3 | Wrist pitch | Hand axis aligned with forearm | Raises hand axis relative to forearm |
| 2 | Hand roll | With shoulder=90°, elbow=wrist=0°, palm faces +X at base=0° | CCW like base rotation when the hand/roll axis points along +Z |

Servo 4 and servo 5 physical angles decrease as their raw input increases.
Servo 4's positive angle convention is the opposite of the original firmware's
positive-downward bend convention. Firmware and terminal joint-angle output now
use the team's positive-upward convention throughout.

For joint angles `q6, q5, q4, q3` (radians in the C API):

```text
forearm_elevation = q5 + q4
horizontal       = 100*cos(q5) + 95*cos(q5 + q4)
x                = horizontal*cos(q6)
y                = horizontal*sin(q6)
z                = 100*sin(q5) + 95*sin(q5 + q4)
hand_pitch       = q5 + q4 + q3
forward wrist q3 = -(q5 + q4)       # hand pitch = 0, roll = 0
backward wrist q3 = pi - (q5 + q4) # hand pitch = pi, roll = pi
```

Position IK can use a base direction 180° away from the target azimuth to
reach backward. Independently, level-hand IK can choose forward hand pitch 0°
with roll 0° (input 0), or backward hand pitch 180° with roll 180° (input 767).
Both place the palm downward at the destination. These orientations are
relative to the base's forward direction. Every base/elbow candidate is tried
with the last completed IK hand orientation before switching to the opposite;
phi crossing 90° does not by itself cause a flip. Startup prefers forward, and
manual movement of servos 2–5 resets that preference. Input-mode changes and
rejected targets do not reset it. The requested `p 185 0 140` target is reachable
with backward hand pitch, approximately +59° wrist pitch, and 180° roll.
Manual two-number commands still bypass automatic pitch/roll control. During
an orientation switch the hand can tilt despite both endpoints being level;
the configured speed limit still applies. Leveling does not implement table
collision detection.

## Raw measurements

### Servo 6 — base

| Input | Degrees |
| ---: | ---: |
| 0 | -120 |
| 250 | -60 |
| 500 | 0 |
| 750 | 60 |
| 1000 | 120 |

### Servo 5 — shoulder

Permitted input: **140–840**.

| Input | Degrees |
| ---: | ---: |
| 140 | 180 |
| 200 | 165 |
| 300 | 140 |
| 400 | 115 |
| 500 | 90 |
| 840 | 0 |

### Servo 4 — elbow

| Input | Degrees |
| ---: | ---: |
| 0 | 120 |
| 250 | 57 |
| 483 | 0 |
| 600 | -27 |
| 700 | -50 |
| 750 | -65 |
| 800 | -75 |
| 1000 | -125 |

### Servo 3 — wrist pitch

Permitted input: **0–945**.

| Input | Degrees |
| ---: | ---: |
| 0 | -120 |
| 100 | -95 |
| 250 | -59 |
| 500 | 0 |
| 700 | 50 |
| 800 | 75 |
| 945 | 110 |

### Servo 2 — hand roll

| Input | Degrees |
| ---: | ---: |
| 0 | 0 |
| 100 | 18 |
| 300 | 68 |
| 500 | 116 |
| 750 | 176 |
| 1000 | 236 |

## Best-fit straight lines

Ordinary least squares over **all listed points**, with an intercept:

```text
angle_degrees = m * input_units + b
m = sum((u - mean(u)) * (a - mean(a))) / sum((u - mean(u))^2)
b = mean(a) - m * mean(u)
R² = 1 - sum((a - (m*u + b))^2) / sum((a - mean(a))^2)
```

| ID | Points | Slope m (deg/unit) | Intercept b (deg) | R² |
| --- | ---: | ---: | ---: | ---: |
| 6 | 5 | 0.240000000000 | -120.000000000000 | 1.000000000000 |
| 5 | 6 | -0.256902636496 | 216.904712476645 | 0.999739033533 |
| 4 | 8 | -0.243739518883 | 119.007276880297 | 0.999792480804 |
| 3 | 7 | 0.242986343981 | -119.948571916607 | 0.999929841372 |
| 2 | 6 | 0.238540145985 | -3.021897810219 | 0.999579772158 |

The team's supplied rounded slopes/intercepts agree with these calculations.
For servo 2, the supplied R² was **0.9980329644**; recomputing ordinary least
squares from the six listed points gives **0.999579772158**. Both are recorded
here to preserve the original report; the table uses the recomputed result.
R² measures agreement with a straight line, not absolute measurement accuracy.

## Firmware mapping and speed

`modules/arm_calibration.c` stores these raw points and uses piecewise-linear
interpolation in both directions. This preserves all measured reference
positions exactly. The best-fit lines above are summaries rather than the
firmware mapping: for example the global shoulder fit predicts 88.453° at
input 500, while the team's definition requires exactly 90° there. Values
outside the permitted calibrated range are rejected, not extrapolated.

| ID | Permitted units | Measured angle range |
| --- | --- | --- |
| 6 | 0–1000 | −120° to +120° |
| 5 | 140–840 | 0° to 180° |
| 4 | 0–1000 | −125° to +120° |
| 3 | 0–945 | −120° to +110° |
| 2 | 0–1000 | 0° to 236° |

Servo 1 has no supplied measurements and retains a nominal 0–1000 → 0–240°
mapping solely for direct-command speed estimation. It is not part of IK.

Speed timing uses the largest absolute slope of the calibration segments
crossed by a move, multiplied by its raw position distance. This bounds angular
speed when the servo interpolates raw units linearly; using only the total
angle difference would allow faster motion through steeper segments. Startup
uses each servo's full permitted raw range because feedback is unavailable.
The largest startup budget is 300° for servo 4 (1000 units × 0.3°/unit), though
its actual measured total angular range is 245°. Consequently the supported
whole-number speed setting is now 10–240°/s to stay within the 30-second packet
limit. The user's current Makefile setting of **60°/s** is preserved.

With the 100/95 mm links and measured −125° elbow limit, the position model's
radial range is approximately **90.15–195 mm**. Shoulder, base and level-hand
constraints further restrict which directions and configurations are reachable.
Raw-unit interpolation through nonlinear calibration segments can cause small
pitch deviations during motion even though endpoint leveling is calibrated.
Host tests check all measurement anchors, interpolation, limit rejection,
calibrated IK/FK round trips, pitch cancellation, roll commands and speed timing.
Physical endpoint measurements remain necessary to assess real tracking error.
