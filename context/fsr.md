# Fingertip force sensors (FSRs) on the arm board

The three FSRs run on the arm board, alongside whichever `DEMO` it is built
with. From the `exo_fsr` branch (af9cfb8), merged into the arm firmware on
December 8, 2026: [modules/fsr.c](../modules/fsr.c), started from
[main.c](../main.c).

## Wiring

| FSR | Pin | ADC channel |
| --- | --- | --- |
| 1 | P14.0 | VADC group 0, channel 0 |
| 2 | P14.1 | VADC group 0, channel 1 |
| 3 | P14.2 | VADC group 0, channel 2 |

Each FSR feeds its pin as a voltage divider. P14.3 and P14.4 are not used.

## What it shows

| Fingers in contact | `fsr_state` | LED1 (P5.9) | LED2 (P5.8) |
| --- | --- | --- | --- |
| None | `FSR_NO_CONTACT` | off | off |
| Some | `FSR_CONTACT_MADE` | on | off |
| All in use | `FSR_OBJECT_HELD` | on | on |
| (taking resting readings) | `FSR_NO_CONTACT` | on | on |

"All in use" is all three, unless one is left out at startup (see below).
`fsr_state`, `fsr_contact_count`, `fsr_contact_mask` (bit n = FSR n+1),
`fsr_used_mask`, `fsr_rest[]`, `fsr_reading[]` (every millisecond), `fsr_tares`
and `fsr_taring` are updated in the interrupt; other code, or the debugger, can
read them.

## Resting readings (since December 9, 2026)

An FSR doesn't read 0 at rest: how it is mounted presses or bends it a little,
and it drifts. So each FSR's thresholds are relative to its own resting
reading, taken with nothing touching:

- **At startup.** `fsr_init()` averages each FSR's reading for half a second
  (`FSR_TARE_MS`) before any demo starts; both LEDs are on meanwhile. The hand
  is open and the arm at home then, so keep objects off the fingertips while the
  board starts.
- **User button 1** (P15.13) takes them again at any time, the same way (both
  LEDs on for half a second). No laptop is needed, so it works on battery too.

After startup the arm terminal shows them, for example:

```text
FSRs at rest: 20 400 4095 of 4095. Contact above 520 900 --, released at or below 220 600 --, each for 30 ms. Button 1 takes the resting readings again.
FSR 3 is not used: it rests at 4095, too near 4095 to show contact (pin floating, or its divider reversed?)
```

- An FSR resting so high that its contact threshold would be at or above 4095 is
  **not used**: it never counts as in contact, and LED2 needs only the others.
  That is usually a floating pin (no FSR, or no resistor to ground) or a divider
  wired the other way round, which reads high at rest and drops when pressed.
- An FSR whose reading moved past its release threshold while resting gets a
  line like `FSR 1 read 750 to 1250 at rest: touched, or a loose wire?`. It is
  still used; press button 1 with nothing touching.

## On the arm terminal (`DEMO=track`)

Every status line and movement report ends with the FSRs: each one's reading
now, its resting reading, which are touching and which aren't used, after the
glove's roll and pitch:

```text
not following; holding the position (camera A: no ball, camera B: no ball) | glove roll 12 pitch -3 | FSR 812 30 4095 (rest 400 25 4095), touching 1, not used: 3
```

And a line of its own whenever an FSR starts or stops touching, with its
reading then, and when button 1 has taken new resting readings:

```text
FSR 1 touching: reads 812, rest 400
FSR 1 released: reads 590, rest 400
FSRs at rest again (button 1): 20 410 4095
```

So an LED that stays on shows up as the FSR that turned it on, and by how much
it is above its rest. Other demos print only the startup line; there, read
`fsr_reading`, `fsr_rest` and `fsr_contact_mask` in the debugger's **WATCH**
panel, or `VADC_G0` → `RES0`–`RES2` in **XPERIPHERALS** for the live readings.

## Contact and release

Every millisecond, a timer interrupt (CCU40 slice 0, which `design.modus`
doesn't use; priority 20, below the XBee's 10) reads the three ADC results and,
for each FSR in use:

- **Contact** once its reading has stayed more than `FSR_CONTACT_MARGIN` (500)
  above its resting reading for `FSR_HOLD_MS` (30 ms).
- **Release** once its reading has stayed at most `FSR_RELEASE_MARGIN` (200)
  above its resting reading for 30 ms.

In between, it keeps its last state. The hold means a spike, or a reading
wavering across a threshold, changes nothing; a press shorter than 30 ms isn't
counted. `fsr_init()` also gives the ADC its longest sample time (2 + 256 analog
clocks, instead of `design.modus`'s 2 + 5), so each FSR's divider charges the
ADC fully and no reading carries over from the channel converted before it. The
scan converts channels 0 to 2 over and over; result register n holds channel n.
No main-loop code is involved, so the arm demos run unchanged (startup takes
half a second longer).

`fsr_init()` busy-waits (`XMC_Delay(1)`) for the resting readings. It first
used `__WFI()`, but sleep mode stops the CCU clock (`SCU_CLK->SLEEPCR.CCUCR` is
off by default), and with it the timer that would wake the CPU: the board hung
in `fsr_init()` with both LEDs on and printed nothing (fixed December 9, 2026).
If the timer still never runs, `fsr_init()` gives up after twice
`FSR_TARE_MS`, prints `FSRs not checked: their 1 ms timer (CCU40) isn't
running` with both LEDs off, and the demo starts anyway.

## Settings

`FSR ?= 1` in the [Makefile](../Makefile) turns it on. `FSR=0` leaves it off
(the ADC is still set up, but no timer runs). It defaults to off for
`DEMO=rob`, which mirrors XBee bytes on LED1.

In the Makefile, in ADC counts of 4095 (about 0.8 mV each):

| Setting | Default | |
| --- | --- | --- |
| `FSR_CONTACT_MARGIN` | 500 | contact more than this above rest |
| `FSR_RELEASE_MARGIN` | 200 | released at most this above rest; must be below the contact margin |
| `FSR_HOLD_MS` | 30 | a reading must stay past a threshold this long |
| `FSR_TARE_MS` | 500 | resting readings are averaged over this long |

Lower margins make a lighter touch count. The build stops with an error if the
release margin isn't below the contact margin, and if the old
`FSR_CONTACT_COUNTS` or `FSR_RELEASE_COUNTS` is set: those were fixed levels
(contact above 400 and release at 300 until December 9, 2026, then 250 and 150
for a few hours), which a preloaded FSR could sit above with nothing touching.

## Changes from the exo_fsr branch

- The branch's configuration still scanned channels 3 and 4 (P14.3, P14.4) after
  `FSR_NUM` went to 3. Their events reached the same interrupt, which neither
  handled nor cleared them. A floating pin reading above 400 would then fire the
  interrupt on every conversion, which the arm's main loop can't afford. The
  arm board's `design.modus` leaves both channels out, so the scan is channels
  0 to 2.
- Only the ADC and P14.0 to P14.2 were added to the arm board's `design.modus`.
  The branch's CAN block is not used.
- The branch used 400 for both contact and release. The arm board releases
  below the contact threshold, so a finger resting near it can't fire the
  interrupt on every conversion.
- `fsr.h` no longer includes `xmc_vadc.h` (only `fsr.c` uses it), and comments
  say 3 FSRs instead of 5.
- Since December 9, 2026 contact isn't detected by the ADC's boundary
  interrupts any more. Those compare against fixed levels shared by all three
  FSRs (the ADC has four boundary registers, and three FSRs with their own two
  levels need six), and they act on single conversions, so one spike flipped an
  LED. The 1 ms timer gives each FSR its own levels and the hold.

To change the ADC settings, open the root
`bsps/TARGET_APP_KIT_XMC47_RELAX_V1/config/design.modus` in the Device
Configurator and save. The generated code in `GeneratedSource/` isn't tracked by
Git, so after pulling a changed `design.modus`, open and save it, or run:

```sh
cd bsps/TARGET_APP_KIT_XMC47_RELAX_V1/config && ~/Applications/ModusToolbox/tools_3.9/device-configurator/device-configurator-cli --build design.modus --library ~/.modustoolbox/global/device-db/release-v4.42.0/props.json,../../../../mtb_shared/mtb-xmclib-cat3/release-v4.7.0/props.json
```

## Test

`tests/test_fsr.c` (run by `python3 tests/run_tests.py`) runs `fsr.c` with a
stand-in ADC, timer and button, with the defaults, with margins of 250 and 100,
and with a 5 ms hold and 100 ms of resting readings. It checks:
- the resting readings (averaged through jitter), each FSR's thresholds above
  its own, the startup message, and both LEDs on while they are taken;
- that a preloaded FSR is no contact at rest, and one resting at 4095 is not
  used, so LED2 needs only the other two;
- that contact and release come exactly `FSR_HOLD_MS` after the reading
  crosses, that shorter spikes and dips change nothing, and that exactly the
  contact level is no contact and exactly the release level releases;
- that button 1 takes new resting readings once per press (not while held, not
  for a bounce shorter than 20 ms), clears contact, starts every hold over, and
  brings a working FSR back into use;
- the warning for an FSR whose reading moved while resting;
- the timer (1 ms from the 144 MHz CCU clock, CCU40 slice 0, priority 20) and
  the ADC's sample time, with the rest of `design.modus`'s input class kept;
- that a timer that never interrupts doesn't hang startup: `fsr_init()` returns
  after twice the resting time with the message and the LEDs off. (The host
  can't show that sleep stops the CCU clock; that was found on the board.)

`tests/test_track.c` with `-DAPP_FSR` (also with `ORIENT=glove`) checks the
status line endings, a line for each FSR that starts or stops touching, none
while button 1 takes resting readings (though contact is cleared then), and the
"at rest again" line after.

A release margin at or above the contact margin, or the old
`FSR_CONTACT_COUNTS`, must fail to build. The test fails when the hold is one
millisecond short, when "all" means all three instead of all in use, when the
button doesn't wait for release, and when the sample time isn't set.
