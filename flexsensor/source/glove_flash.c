#if defined(APP_GLOVE)

#include "glove_flash.h"
#include "xmc_flash.h"

#define STORE_OFFSET 0x1C0000UL     /* sector 15 from the start of the flash */
#define STORE_SIZE   0x40000UL
#define CACHED_BASE  0x08000000UL   /* where the linker script places the image (FLASH_1_cached) */

extern const char eText[];         /* the end of the image, from the linker script */

static uint32_t *store(uint32_t offset) { return (uint32_t *)(XMC_FLASH_UNCACHED_BASE + STORE_OFFSET + offset); }

static bool done_well(void)
{
    return (XMC_FLASH_GetStatus() & ((uint32_t)XMC_FLASH_STATUS_OPERATION_ERROR |
                                     (uint32_t)XMC_FLASH_STATUS_COMMAND_SEQUENCE_ERROR |
                                     (uint32_t)XMC_FLASH_STATUS_PROTECTION_ERROR)) == 0U;
}

/* The CPU waits while the flash is busy (the code runs from it): about 5 ms to
   program a page, and seconds to erase the sector. */
static bool erase(void)
{
    XMC_FLASH_EraseSector(store(0));
    return done_well();
}

static bool program(uint32_t offset, const uint32_t words[GLOVE_STORE_PAGE / 4U])
{
    XMC_FLASH_ProgramPage(store(offset), words);
    return done_well();
}

const char *glove_flash_open(glove_flash_t *flash)
{
    if ((uint32_t)eText - CACHED_BASE > STORE_OFFSET) {
        return "the firmware has grown into the last flash sector";
    }
    flash->base = (const volatile uint8_t *)store(0);
    flash->size = STORE_SIZE;
    flash->erase = erase;
    flash->program = program;
    return 0;
}

#endif
