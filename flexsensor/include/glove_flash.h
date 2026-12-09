#ifndef GLOVE_FLASH_H
#define GLOVE_FLASH_H

#include "glove_store.h"

/* Where the glove keeps its calibrations (glove_store.h): the XMC4700's last
   flash sector (sector 15, 256 KB at 0x0C1C0000). Flashing the firmware leaves
   it alone, since the J-Link erases only the sectors the image needs. Returns
   NULL when it can be used, else why not. */
const char *glove_flash_open(glove_flash_t *flash);

#endif
