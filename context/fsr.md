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

Each FSR feeds its pin as a voltage divider. A finger counts as touching once
its reading goes above 400 of 4095 (about 0.32 V with the board's 3.3 V
reference). It counts as released once the reading drops to 300 or below (about
0.24 V). In between, it keeps its last state, so a reading wavering near either
threshold doesn't flicker the LEDs. P14.3 and P14.4 are not used.

## What it shows

| Fingers in contact | `fsr_state` | LED1 (P5.9) | LED2 (P5.8) |
| --- | --- | --- | --- |
| None | `FSR_NO_CONTACT` | off | off |
| Some | `FSR_CONTACT_MADE` | on | off |
| All three | `FSR_OBJECT_HELD` | on | on |

`fsr_state`, `fsr_contact_count` and `fsr_contact_mask` (bit n = channel n) are
updated in the interrupt; other code can read them.

## How it works

- `design.modus` sets up the ADC: the scan converts channels 0 to 2 over and
  over, with group boundaries 0 and 400 (the contact threshold). `fsr_init()`
  sets the module's global boundary 0 to the release threshold, 300. Nothing
  else on the arm board uses the ADC.
- Each channel starts out waiting for a reading above 400 (OUTBOUND, upper
  boundary = group boundary 1). When one arrives, the group 0 interrupt
  (`VADC0_G0_0_IRQHandler`, priority 1) marks that finger in contact. It then
  switches the channel to wait for a reading of 0 to 300 (INBOUND, upper
  boundary = global boundary 0), and switches it back on release. The interrupt
  runs only on these changes.
- While it switches a channel, `wait_for()` clears the channel's event and turns
  event generation off until the new boundary and mode are set. Any event raised
  afterwards is a real one in the new mode.
- No main-loop code is involved, so the arm demos run unchanged.

## Build switch

`FSR ?= 1` in the [Makefile](../Makefile) turns it on. `FSR=0` leaves it off
(the ADC is still set up, but its interrupt stays disabled). It defaults to
off for `DEMO=rob`, which mirrors XBee bytes on LED1.

The thresholds are set in two places:
- **Release:** `FSR_RELEASE_COUNTS ?= 300` in the Makefile.
- **Contact:** the group 0 upper boundary (400) in `design.modus`.

The release threshold must be below the contact threshold, or the build stops
with an error.

## Changes from the exo_fsr branch

- The branch's configuration still scanned channels 3 and 4 (P14.3, P14.4) after
  `FSR_NUM` went to 3. Their events reached the same interrupt, which neither
  handled nor cleared them. A floating pin reading above 400 would then fire the
  interrupt on every conversion, which the arm's main loop can't afford. The
  arm board's `design.modus` leaves both channels out, so the scan is channels
  0 to 2.
- Only the ADC and P14.0 to P14.2 were added to the arm board's `design.modus`.
  The branch's CAN block is not used.
- The branch used 400 for both contact and release. The arm board releases at
  300, so a finger resting near 400 can't fire the interrupt on every
  conversion.
- `fsr.h` no longer includes `xmc_vadc.h` (only `fsr.c` uses it), and comments
  say 3 FSRs instead of 5.

To change the ADC settings, open the root
`bsps/TARGET_APP_KIT_XMC47_RELAX_V1/config/design.modus` in the Device
Configurator and save. The generated code in `GeneratedSource/` isn't tracked by
Git, so after pulling a changed `design.modus`, open and save it, or run:

```sh
cd bsps/TARGET_APP_KIT_XMC47_RELAX_V1/config && ~/Applications/ModusToolbox/tools_3.9/device-configurator/device-configurator-cli --build design.modus --library ~/.modustoolbox/global/device-db/release-v4.42.0/props.json,../../../../mtb_shared/mtb-xmclib-cat3/release-v4.7.0/props.json
```

## Test

`tests/test_fsr.c` (run by `python3 tests/run_tests.py`) runs `fsr.c` against
a stand-in ADC, with release thresholds of 300 and 350. It checks:
- presses and releases, including several fingers changing in one interrupt,
  and the LEDs;
- that readings wavering around 400, or anywhere between the two thresholds,
  cause no extra interrupts;
- that exactly 400 counts as no contact and exactly 300 counts as release;
- that a boundary is never switched while events can fire.

A release threshold of 400 must fail to build.
