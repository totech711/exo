# shared/

Code used by more than one board. Both `robot/Makefile` and `glove/Makefile`
add this folder with `SEARCH+=../shared`, so every `.c` file here is compiled
into both firmware images and headers are included by name (for example
`#include "protocol.h"`).

Put things here that both ends must agree on, such as the XBee message layout
sent from the glove to the robot. Keep a single definition so a format change
updates both boards in the same commit.

Code here must not depend on one board's `design.modus` names (pin or
peripheral aliases from `cycfg_*.h`); pass those in from the project instead.
