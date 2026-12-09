/* modules/fsr.c on the host. A stand-in ADC holds each FSR's latest reading,
   and tick() runs the 1 ms timer interrupt (so does XMC_Delay(), which
   fsr_init() busy-waits in while it takes the resting readings). The test
   checks the resting readings, each FSR's thresholds above its own, the hold
   time, user button 1, the LEDs, the timer and ADC setup, and that a dead timer
   doesn't hang startup. */
#include "fsr.h"
#include "cybsp.h"
#include "xmc_ccu4.h"
#include "xmc_scu.h"
#include "xmc_vadc.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CONTACT FSR_CONTACT_MARGIN
#define RELEASE FSR_RELEASE_MARGIN
#define HOLD FSR_HOLD_MS
#define TARE FSR_TARE_MS
#define BUTTON_MS 20U           /* as fsr.c */
#define CCU_HZ 144000000U       /* the XMC4700's CCU clock */

VADC_G_TypeDef test_vadc_g0;
XMC_CCU4_MODULE_t test_ccu40;
XMC_CCU4_SLICE_t test_ccu40_cc40;
const XMC_VADC_GROUP_CLASS_t vadc_0_0_iclass_0 = { 5U, 0U, 7U, 0U };    /* as design.modus, but emux 7 to see it kept */

void CCU40_0_IRQHandler(void);

static unsigned reading[FSR_NUM], jitter[FSR_NUM];
static bool led[10];
static bool button;
static unsigned ticks, cleared;
static char output[4096];
static size_t output_length;

static XMC_VADC_GROUP_CLASS_t sample_class;
static int class_inits, scans;
static bool ccu_init, prescaler, compare_init, event_enabled, clock_enabled, timer_started, irq_enabled;
static unsigned period, compare = 99U, shadow, irq_priority, scans_at_timer_start;
static int node = -1;
static int failures;

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); failures++; } } while (0)

void XMC_GPIO_SetOutputHigh(int port, uint8_t pin) { CHECK(port == 5); led[pin] = true; }
void XMC_GPIO_SetOutputLow(int port, uint8_t pin) { CHECK(port == 5); led[pin] = false; }
uint32_t XMC_GPIO_GetInput(int port, uint8_t pin) { CHECK(port == 15 && pin == 13U); return button ? 0U : 1U; }
void XMC_UART_CH_Transmit(int channel, uint16_t data)
{
    CHECK(channel == CYBSP_DEBUG_UART_HW);
    if (data != '\r' && output_length + 1U < sizeof(output)) { output[output_length++] = (char)data; }
}
void NVIC_SetPriority(int irq, unsigned priority) { CHECK(irq == CCU40_0_IRQn); irq_priority = priority; }
void NVIC_EnableIRQ(int irq) { CHECK(irq == CCU40_0_IRQn); irq_enabled = true; }

void XMC_VADC_GROUP_InputClassInit(VADC_G_TypeDef *group, const XMC_VADC_GROUP_CLASS_t config,
                                   const XMC_VADC_GROUP_CONV_t conv_type, const uint32_t set_num)
{
    CHECK(group == VADC_G0 && conv_type == XMC_VADC_GROUP_CONV_STD && set_num == 0U);
    sample_class = config;
    class_inits++;
}
void XMC_VADC_GROUP_ScanTriggerConversion(VADC_G_TypeDef *group) { CHECK(group == VADC_G0); scans++; }
uint16_t XMC_VADC_GROUP_GetResult(VADC_G_TypeDef *group, const uint32_t res_reg)
{
    CHECK(group == VADC_G0 && res_reg < FSR_NUM && scans > 0);
    /* Up and down by the jitter on alternate milliseconds, averaging the reading. */
    unsigned value = ticks % 2U ? reading[res_reg] + jitter[res_reg] : reading[res_reg] - jitter[res_reg];
    return (uint16_t)(value > 4095U ? 4095U : value);
}

uint32_t XMC_SCU_CLOCK_GetCcuClockFrequency(void) { return CCU_HZ; }
void XMC_CCU4_Init(XMC_CCU4_MODULE_t *module, XMC_CCU4_SLICE_MCMS_ACTION_t action)
{
    CHECK(module == CCU40 && action == XMC_CCU4_SLICE_MCMS_ACTION_TRANSFER_PR_CR);
    ccu_init = true;
}
void XMC_CCU4_StartPrescaler(XMC_CCU4_MODULE_t *module) { CHECK(module == CCU40 && ccu_init); prescaler = true; }
void XMC_CCU4_SLICE_CompareInit(XMC_CCU4_SLICE_t *slice, const XMC_CCU4_SLICE_COMPARE_CONFIG_t *config)
{
    CHECK(slice == CCU40_CC40 && ccu_init);
    CHECK(config->timer_mode == XMC_CCU4_SLICE_TIMER_COUNT_MODE_EA);
    CHECK(config->monoshot == XMC_CCU4_SLICE_TIMER_REPEAT_MODE_REPEAT);
    CHECK(config->prescaler_initval == XMC_CCU4_SLICE_PRESCALER_64);
    compare_init = true;
}
void XMC_CCU4_SLICE_SetTimerPeriodMatch(XMC_CCU4_SLICE_t *slice, uint16_t value) { CHECK(slice == CCU40_CC40); period = value; }
void XMC_CCU4_SLICE_SetTimerCompareMatch(XMC_CCU4_SLICE_t *slice, uint16_t value) { CHECK(slice == CCU40_CC40); compare = value; }
void XMC_CCU4_EnableShadowTransfer(XMC_CCU4_MODULE_t *module, uint32_t mask) { CHECK(module == CCU40); shadow = mask; }
void XMC_CCU4_SLICE_EnableEvent(XMC_CCU4_SLICE_t *slice, XMC_CCU4_SLICE_IRQ_ID_t event)
{
    CHECK(slice == CCU40_CC40 && event == XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
    event_enabled = true;
}
void XMC_CCU4_SLICE_SetInterruptNode(XMC_CCU4_SLICE_t *slice, XMC_CCU4_SLICE_IRQ_ID_t event, XMC_CCU4_SLICE_SR_ID_t sr)
{
    CHECK(slice == CCU40_CC40 && event == XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
    node = (int)sr;
}
void XMC_CCU4_SLICE_ClearEvent(XMC_CCU4_SLICE_t *slice, XMC_CCU4_SLICE_IRQ_ID_t event)
{
    CHECK(slice == CCU40_CC40 && event == XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
    cleared++;
}
void XMC_CCU4_EnableClock(XMC_CCU4_MODULE_t *module, uint8_t slice_number)
{
    CHECK(module == CCU40 && slice_number == 0U);
    clock_enabled = true;
}
void XMC_CCU4_SLICE_StartTimer(XMC_CCU4_SLICE_t *slice)
{
    CHECK(slice == CCU40_CC40 && compare_init && prescaler && clock_enabled && irq_enabled);
    timer_started = true;
    scans_at_timer_start = (unsigned)scans;
}

static void tick(void)
{
    ticks++;
    CCU40_0_IRQHandler();
}

/* fsr_init() waits here, a millisecond at a time, while it takes the resting
   readings: both LEDs are on, and the timer interrupts unless it is dead. */
static bool timer_dead;
static unsigned delays;
void XMC_Delay(uint32_t milliseconds)
{
    CHECK(milliseconds == 1U && timer_started && fsr_taring);
    CHECK(led[CYBSP_USER_LED1_PIN] && led[CYBSP_USER_LED2_PIN]);
    delays++;
    if (!timer_dead) { tick(); }
}

static void ticks_of(unsigned count)
{
    for (unsigned i = 0; i < count; ++i) { tick(); }
}

static void set(unsigned r0, unsigned r1, unsigned r2)
{
    reading[0] = r0;
    reading[1] = r1;
    reading[2] = r2;
}

static void expect(fsr_state_t state, uint8_t mask, bool led1, bool led2)
{
    unsigned count = 0;
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) { count += (mask >> ch) & 1U; }
    CHECK(fsr_state == state);
    CHECK(fsr_contact_mask == mask);
    CHECK(fsr_contact_count == count);
    CHECK(led[CYBSP_USER_LED1_PIN] == led1);
    CHECK(led[CYBSP_USER_LED2_PIN] == led2);
}

static bool printed(const char *text) { return strstr(output, text) != NULL; }

/* Takes the resting readings now in reading[] by pressing button 1. */
static void press_button(void)
{
    button = true;
    ticks_of(BUTTON_MS);
    CHECK(fsr_taring);
    CHECK(led[CYBSP_USER_LED1_PIN] && led[CYBSP_USER_LED2_PIN]);
    expect(FSR_NO_CONTACT, 0U, true, true);
    ticks_of(TARE + 50U);   /* held down: one tare only */
    button = false;
    ticks_of(BUTTON_MS);
}

int main(void)
{
    char line[300];

    /* Startup: FSR 1 rests at 20, FSR 2 is preloaded to 400, FSR 3's pin is at
       full scale. FSRs 1 and 2 jitter a little. */
    set(20U, 400U, 4095U);
    jitter[0] = 5U;
    jitter[1] = 10U;
    fsr_init();
    CHECK(ticks == TARE);
    CHECK(fsr_tares == 1U && !fsr_taring);
    CHECK(fsr_rest[0] == 20U && fsr_rest[1] == 400U && fsr_rest[2] == 4095U);
    CHECK(fsr_used_mask == 3U);
    expect(FSR_NO_CONTACT, 0U, false, false);

    /* The ADC's longest sample time, the rest of design.modus's class kept;
       the scan runs before the timer starts. */
    CHECK(class_inits == 1 && sample_class.sample_time_std_conv == 31U);
    CHECK(sample_class.conversion_mode_standard == 0U && sample_class.sampling_phase_emux_channel == 7U);
    CHECK(scans == 1 && scans_at_timer_start == 1U);
    /* 1 ms period-match interrupts from CCU40 slice 0. */
    CHECK(period == CCU_HZ / 64U / 1000U - 1U && compare == 0U);
    CHECK(shadow == (XMC_CCU4_SHADOW_TRANSFER_SLICE_0 | XMC_CCU4_SHADOW_TRANSFER_PRESCALER_SLICE_0));
    CHECK(event_enabled && node == XMC_CCU4_SLICE_SR_ID_0 && irq_priority == 20U);
    CHECK(cleared == ticks);

    snprintf(line, sizeof(line), "FSRs at rest: 20 400 4095 of 4095. Contact above %u %u --, "
             "released at or below %u %u --, each for %u ms. Button 1 takes the resting readings again.\n",
             20U + CONTACT, 400U + CONTACT, 20U + RELEASE, 400U + RELEASE, HOLD);
    CHECK(printed(line));
    CHECK(printed("FSR 3 is not used: it rests at 4095, too near 4095 to show contact "
                  "(pin floating, or its divider reversed?)\n"));
    CHECK(!printed(" read "));  /* the jitter stays below the release thresholds */
    if (failures != 0) { fprintf(stderr, "%s", output); }

    /* At rest, the preloaded FSR 2 is no contact. */
    ticks_of(1000U);
    expect(FSR_NO_CONTACT, 0U, false, false);
    jitter[0] = jitter[1] = 0U;

    /* Contact once the reading has stayed above rest + CONTACT for HOLD ms. */
    set(20U + CONTACT + 1U, 400U, 4095U);
    ticks_of(HOLD - 1U);
    expect(FSR_NO_CONTACT, 0U, false, false);
    tick();
    expect(FSR_CONTACT_MADE, 1U, true, false);
    CHECK(fsr_reading[0] == 20U + CONTACT + 1U && fsr_reading[1] == 400U && fsr_reading[2] == 4095U);

    /* Spikes shorter than HOLD, or a reading at rest + CONTACT itself, are not contact. */
    for (unsigned i = 0; i < 20U; ++i) {
        reading[1] = 400U + CONTACT + 1U;
        ticks_of(HOLD - 1U);
        reading[1] = 400U;
        tick();
    }
    reading[1] = 400U + CONTACT;
    ticks_of(5U * HOLD);
    expect(FSR_CONTACT_MADE, 1U, true, false);

    /* FSR 3 isn't used, so FSRs 1 and 2 are all of them. */
    reading[1] = 4095U;
    ticks_of(HOLD);
    expect(FSR_OBJECT_HELD, 3U, true, true);

    /* Between the thresholds stays in contact; at rest + RELEASE, released after HOLD ms. */
    reading[0] = 20U + RELEASE + 1U;
    ticks_of(5U * HOLD);
    expect(FSR_OBJECT_HELD, 3U, true, true);
    for (unsigned i = 0; i < 20U; ++i) {
        reading[0] = 20U + RELEASE;
        ticks_of(HOLD - 1U);
        reading[0] = 20U + CONTACT + 1U;
        tick();
    }
    expect(FSR_OBJECT_HELD, 3U, true, true);
    reading[0] = 20U + RELEASE;
    ticks_of(HOLD);
    expect(FSR_CONTACT_MADE, 2U, true, false);
    reading[1] = 0U;
    ticks_of(HOLD);
    expect(FSR_NO_CONTACT, 0U, false, false);

    /* A bouncing button press shorter than BUTTON_MS does nothing. */
    for (unsigned i = 0; i < 10U; ++i) {
        button = true;
        ticks_of(BUTTON_MS - 1U);
        button = false;
        tick();
    }
    CHECK(fsr_rest[0] == 20U && fsr_used_mask == 3U);
    expect(FSR_NO_CONTACT, 0U, false, false);

    /* Button 1 takes new resting readings, clearing any contact first. FSR 3
       now works, so all three must touch for LED2. */
    set(20U + CONTACT + 1U, 400U, 4095U);
    ticks_of(HOLD);
    expect(FSR_CONTACT_MADE, 1U, true, false);
    set(100U, 50U, 30U);
    unsigned before = ticks;
    press_button();
    CHECK(ticks == before + BUTTON_MS + TARE + 50U + BUTTON_MS);
    CHECK(fsr_tares == 2U && !fsr_taring);
    CHECK(fsr_rest[0] == 100U && fsr_rest[1] == 50U && fsr_rest[2] == 30U);
    CHECK(fsr_used_mask == 7U);
    expect(FSR_NO_CONTACT, 0U, false, false);
    set(100U + CONTACT + 1U, 50U + CONTACT + 1U, 30U);
    ticks_of(HOLD);
    expect(FSR_CONTACT_MADE, 3U, true, false);
    reading[2] = 30U + CONTACT + 1U;
    ticks_of(HOLD);
    expect(FSR_OBJECT_HELD, 7U, true, true);
    /* The old thresholds are gone: FSR 2 at its old release level (above its new one) stays in contact. */
    reading[1] = 400U + RELEASE;
    ticks_of(5U * HOLD);
    expect(FSR_OBJECT_HELD, 7U, true, true);

    /* FSR 1 nearly released when the resting readings are taken again: its
       hold starts over afterwards. */
    reading[0] = 100U + RELEASE;
    ticks_of(HOLD - 1U);
    expect(FSR_OBJECT_HELD, 7U, true, true);

    /* Taken again at startup with FSR 1 swinging past its release threshold:
       it says so. */
    set(1000U, 50U, 30U);
    jitter[0] = RELEASE + 50U;
    output_length = 0;
    memset(output, 0, sizeof(output));
    fsr_init();
    snprintf(line, sizeof(line), "FSR 1 read %u to %u at rest: touched, or a loose wire? "
             "Press button 1 with nothing touching.\n", 1000U - RELEASE - 50U, 1000U + RELEASE + 50U);
    CHECK(printed(line));
    CHECK(!printed("FSR 2") && !printed("not used"));
    CHECK(fsr_tares == 3U);
    CHECK(fsr_used_mask == 7U);
    expect(FSR_NO_CONTACT, 0U, false, false);
    if (failures != 0) { fprintf(stderr, "%s", output); }
    jitter[0] = 0U;
    reading[0] = 1000U + CONTACT + 1U;
    tick();
    expect(FSR_NO_CONTACT, 0U, false, false);
    ticks_of(HOLD - 1U);
    expect(FSR_CONTACT_MADE, 1U, true, false);

    /* A timer that never interrupts: fsr_init() gives up after twice the
       resting time, says so with the LEDs off, and returns, so the demo runs. */
    timer_dead = true;
    delays = 0;
    output_length = 0;
    memset(output, 0, sizeof(output));
    fsr_init();
    CHECK(delays == 2U * TARE);
    CHECK(printed("FSRs not checked: their 1 ms timer (CCU40) isn't running\n") && !printed("FSRs at rest"));
    CHECK(!led[CYBSP_USER_LED1_PIN] && !led[CYBSP_USER_LED2_PIN]);

    if (failures != 0) { return EXIT_FAILURE; }
    printf("PASS test_fsr (contact %u above rest, release at %u above, %u ms hold, %u ms rest)\n",
           CONTACT, RELEASE, HOLD, TARE);
    return EXIT_SUCCESS;
}
