/* The glove's calibrations kept in flash (flexsensor/source/glove_store.c), on a
   simulated sector of a few pages: kept across restarts, used only with the same
   built-in calibration, not written again when unchanged, the sector erased when
   full keeping the other kind, and bad pages or failed writes passed over. */

#include "glove_store.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define PAGES 4U
#define WORDS (GLOVE_STORE_PAGE / 4U)

static uint32_t sector[PAGES * WORDS];
static unsigned programs, erases;
static int fail_page = -1;          /* a page whose write fails */

static bool sector_erase(void)
{
    memset(sector, 0, sizeof(sector));
    erases++;
    return true;
}

static bool sector_program(uint32_t offset, const uint32_t words[WORDS])
{
    assert(offset % GLOVE_STORE_PAGE == 0U && offset < sizeof(sector));
    const unsigned page = offset / GLOVE_STORE_PAGE;
    for (unsigned i = 0; i < WORDS; i++) { assert(sector[page * WORDS + i] == 0U); }
    programs++;
    if ((int)page == fail_page) {
        sector[page * WORDS] = 0xDEADBEEFU;     /* half written */
        return false;
    }
    memcpy(&sector[page * WORDS], words, GLOVE_STORE_PAGE);
    return true;
}

static const glove_flash_t flash = { (const volatile uint8_t *)sector, sizeof(sector), sector_erase, sector_program };

static const float fingers_a[30] = { 1, 0.5f, -0.45f, 0.1f, 2000, 400, 0, 0, 0, 0, 0, 0, 1, 1, 2, 0.3f, 1800, 350.5f };
static const float fingers_b[30] = { 0, 0, 0, 0, 0, 0, 1, 0.3f, -0.3f, 0.4f, 2000, 460 };
static const float imu_a[9] = { -0.95f, 0.05f, -0.3f, 0, -0.98f, -0.17f, -0.31f, -0.16f, 0.94f };

static bool got(glove_store_kind_t kind, const char *built_in, const float *expect, unsigned count, const char *from)
{
    float v[GLOVE_STORE_VALUES];
    char text[GLOVE_STORE_FROM];
    if (!glove_store_get(kind, built_in, v, count, text, sizeof(text))) { return false; }
    assert(memcmp(v, expect, count * sizeof(float)) == 0 && strcmp(text, from) == 0);
    return true;
}

int main(void)
{
    const char *a = "calibration/glove/2026-12-09_10-00-00.h", *b = "calibration/glove/2026-12-09_12-00-00.h";

    /* Nothing kept: nothing found. */
    glove_store_init(&flash);
    assert(!got(GLOVE_STORE_FINGERS, a, fingers_a, 30U, "") && !glove_store_full());

    /* Kept, and found after a restart, only with the same built-in name and count. */
    assert(glove_store_put(GLOVE_STORE_FINGERS, a, fingers_a, 30U, "calibrated on the glove") && programs == 1U);
    glove_store_init(&flash);
    assert(got(GLOVE_STORE_FINGERS, a, fingers_a, 30U, "calibrated on the glove"));
    assert(!got(GLOVE_STORE_FINGERS, b, fingers_a, 30U, "") && !got(GLOVE_STORE_IMU, a, imu_a, 9U, ""));
    float v[GLOVE_STORE_VALUES];
    assert(!glove_store_get(GLOVE_STORE_FINGERS, a, v, 29U, 0, 0));

    /* The same again is not written. */
    assert(glove_store_put(GLOVE_STORE_FINGERS, a, fingers_a, 30U, "calibrated on the glove") && programs == 1U);

    /* The other kind, then a newer one of the first: each newest is found. */
    assert(glove_store_put(GLOVE_STORE_IMU, a, imu_a, 9U, "calibrated on the glove"));
    assert(glove_store_put(GLOVE_STORE_FINGERS, a, fingers_b, 30U, "loaded from the glove terminal"));
    glove_store_init(&flash);
    assert(got(GLOVE_STORE_FINGERS, a, fingers_b, 30U, "loaded from the glove terminal"));
    assert(got(GLOVE_STORE_IMU, a, imu_a, 9U, "calibrated on the glove"));

    /* A record spoiled afterwards is passed over: the one before it is used. */
    sector[2U * WORDS + 5U] ^= 1U;
    glove_store_init(&flash);
    assert(got(GLOVE_STORE_FINGERS, a, fingers_a, 30U, "calibrated on the glove"));
    sector[2U * WORDS + 5U] ^= 1U;
    glove_store_init(&flash);

    /* Full (4 pages): the next one erases the sector first, keeping the newest
       IMU record. */
    assert(glove_store_put(GLOVE_STORE_FINGERS, b, fingers_a, 30U, "calibrated on the glove") && glove_store_full());
    assert(erases == 0U);
    assert(glove_store_put(GLOVE_STORE_FINGERS, b, fingers_b, 30U, "dropped with u") && erases == 1U);
    glove_store_init(&flash);
    assert(got(GLOVE_STORE_FINGERS, b, fingers_b, 30U, "dropped with u"));
    assert(got(GLOVE_STORE_IMU, a, imu_a, 9U, "calibrated on the glove") && !glove_store_full());

    /* A write that fails is passed over; the next page is used. A page with
       something else in it is never written. */
    fail_page = 2;
    assert(glove_store_put(GLOVE_STORE_IMU, b, imu_a, 9U, "loaded from the glove terminal"));
    fail_page = -1;
    glove_store_init(&flash);
    assert(got(GLOVE_STORE_IMU, b, imu_a, 9U, "loaded from the glove terminal") && glove_store_full());

    /* Long texts are cut, and the same long name still matches. */
    char long_name[200];
    memset(long_name, 'n', sizeof(long_name) - 1U);
    long_name[sizeof(long_name) - 1U] = '\0';
    char long_from[100];
    memset(long_from, 'f', sizeof(long_from) - 1U);
    long_from[sizeof(long_from) - 1U] = '\0';
    assert(glove_store_put(GLOVE_STORE_FINGERS, long_name, fingers_a, 30U, long_from));
    char cut[GLOVE_STORE_FROM];
    memcpy(cut, long_from, sizeof(cut) - 1U);
    cut[sizeof(cut) - 1U] = '\0';
    glove_store_init(&flash);
    assert(got(GLOVE_STORE_FINGERS, long_name, fingers_a, 30U, cut));

    /* No flash: nothing kept. */
    glove_store_init(0);
    assert(!glove_store_put(GLOVE_STORE_FINGERS, a, fingers_a, 30U, "x") && !got(GLOVE_STORE_FINGERS, a, fingers_a, 30U, ""));
    assert(!glove_store_full());

    puts("PASS: glove calibration store (kept across restarts, only with the same built-in calibration, not "
         "written twice, erased when full keeping the other kind, spoiled records and failed writes passed over)");
    return 0;
}
