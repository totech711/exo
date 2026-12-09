#include "XMC4700.h"
#include "cybsp.h"
#include "xmc_vadc.h"
#include "xmc_ccu4.h"
#include "xmc_scu.h"
#include "fsr.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>

#if defined(FSR_CONTACT_COUNTS) || defined(FSR_RELEASE_COUNTS)
#error "FSR_CONTACT_COUNTS and FSR_RELEASE_COUNTS are now FSR_CONTACT_MARGIN and FSR_RELEASE_MARGIN: counts above each FSR's resting reading"
#endif
#if FSR_CONTACT_MARGIN < 1 || FSR_CONTACT_MARGIN > 4094
#error "FSR_CONTACT_MARGIN must be from 1 to 4094 (ADC counts of 4095)"
#endif
#if FSR_RELEASE_MARGIN < 0 || FSR_RELEASE_MARGIN >= FSR_CONTACT_MARGIN
#error "FSR_RELEASE_MARGIN must be from 0 to below FSR_CONTACT_MARGIN"
#endif
#if FSR_HOLD_MS < 1 || FSR_HOLD_MS > 10000
#error "FSR_HOLD_MS must be from 1 to 10000"
#endif
#if FSR_TARE_MS < 10 || FSR_TARE_MS > 10000
#error "FSR_TARE_MS must be from 10 to 10000"
#endif

#define FSR_FULL_SCALE    4095U
#define FSR_TICK_HZ       1000U     // checks per second, by CCU40 slice 0
#define FSR_TICK_PRIORITY 20U       // less urgent than the XBee receive interrupt (10)
#define FSR_BUTTON_MS     20U       // button 1 must stay pressed this long to take the resting readings
#define FSR_SAMPLE_TIME   31U       // ADC sample phase of 2 + 256 analog clocks, the longest

volatile fsr_state_t fsr_state = FSR_NO_CONTACT;
volatile uint8_t     fsr_contact_count = 0;
volatile uint8_t     fsr_contact_mask  = 0;
volatile uint8_t     fsr_used_mask     = 0;
volatile uint16_t    fsr_rest[FSR_NUM];
volatile uint16_t    fsr_reading[FSR_NUM];
volatile uint16_t    fsr_tares = 0;
volatile bool        fsr_taring = false;

typedef struct {
    uint16_t contact;   // in contact above this reading
    uint16_t release;   // released at or below this reading
    uint16_t held_ms;   // how long the reading has been past the other state's threshold
} fsr_level_t;

static fsr_level_t level[FSR_NUM];

// Resting readings being taken: milliseconds left (0 = checking), and the readings so far
static volatile uint16_t tare_left = 0;
static uint32_t tare_sum[FSR_NUM];
static uint16_t tare_low[FSR_NUM], tare_high[FSR_NUM];

static bool     button_down = false;
static uint16_t button_ms = 0;

// Only fsr_init() prints, before any demo starts.
static void say(const char *format, ...)
{
    char buffer[160];
    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    for (const char *c = buffer; *c != '\0'; ++c) {
        if (*c == '\n') { XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r'); }
        XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, (uint16_t)*c);
    }
}

static bool used(unsigned ch) { return (fsr_used_mask & (1U << ch)) != 0U; }

// Runs when every FSR in use is in contact -> turns on the "object held" LED
void fsr_object_held(void){
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
}

// LED1 while any FSR is in contact, LED2 too while every FSR in use is
static void show(void)
{
    if (fsr_contact_count == 0U) {
        fsr_state = FSR_NO_CONTACT;
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    } else if (fsr_contact_mask == fsr_used_mask) {
        fsr_state = FSR_OBJECT_HELD;
        XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        fsr_object_held();
    } else {
        fsr_state = FSR_CONTACT_MADE;
        XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    }
}

// Starts taking the resting readings: both LEDs on, nothing in contact.
static void start_tare(void)
{
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        tare_sum[ch] = 0U;
        tare_low[ch] = FSR_FULL_SCALE;
        tare_high[ch] = 0U;
        level[ch].held_ms = 0U;
    }
    fsr_contact_mask = 0U;
    fsr_contact_count = 0U;
    fsr_state = FSR_NO_CONTACT;
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    tare_left = FSR_TARE_MS;
    fsr_taring = true;
}

// One millisecond of resting readings. At the end, each FSR's thresholds sit
// its margins above its average; one resting too near full scale for contact
// is not used.
static void tare(const uint16_t reading[FSR_NUM])
{
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        tare_sum[ch] += reading[ch];
        if (reading[ch] < tare_low[ch]) { tare_low[ch] = reading[ch]; }
        if (reading[ch] > tare_high[ch]) { tare_high[ch] = reading[ch]; }
    }
    if (--tare_left != 0U) { return; }

    uint8_t in_use = 0U;
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        const uint32_t rest = (tare_sum[ch] + FSR_TARE_MS / 2U) / FSR_TARE_MS;
        fsr_rest[ch] = (uint16_t)rest;
        if (rest + FSR_CONTACT_MARGIN < FSR_FULL_SCALE) {
            in_use |= (uint8_t)(1U << ch);
            level[ch].contact = (uint16_t)(rest + FSR_CONTACT_MARGIN);
            level[ch].release = (uint16_t)(rest + FSR_RELEASE_MARGIN);
        }
    }
    fsr_used_mask = in_use;
    fsr_tares++;
    fsr_taring = false;
    show();
}

// Moves FSR ch to the other state once its reading has stayed past that
// state's threshold for FSR_HOLD_MS. Returns true if it moved.
static bool check(unsigned ch, uint16_t reading)
{
    const uint8_t bit = (uint8_t)(1U << ch);
    const bool touching = (fsr_contact_mask & bit) != 0U;
    fsr_level_t *const l = &level[ch];
    if (touching ? reading > l->release : reading <= l->contact) {
        l->held_ms = 0U;
        return false;
    }
    if (++l->held_ms < FSR_HOLD_MS) { return false; }
    l->held_ms = 0U;
    if (touching) {
        fsr_contact_mask &= (uint8_t)~bit;
        fsr_contact_count--;
    } else {
        fsr_contact_mask |= bit;
        fsr_contact_count++;
    }
    return true;
}

// True once per press of user button 1, which reads low while pressed.
static bool button_pressed(void)
{
    const bool down = XMC_GPIO_GetInput(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_PIN) == 0U;
    if (down == button_down) {
        button_ms = 0U;
        return false;
    }
    if (++button_ms < FSR_BUTTON_MS) { return false; }
    button_ms = 0U;
    button_down = down;
    return down;
}

// Every millisecond. Result register n holds channel n (design.modus).
void CCU40_0_IRQHandler(void)
{
    XMC_CCU4_SLICE_ClearEvent(CCU40_CC40, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
    if (button_pressed()) { start_tare(); }

    uint16_t reading[FSR_NUM];
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        reading[ch] = (uint16_t)(XMC_VADC_GROUP_GetResult(VADC_G0, ch) & FSR_FULL_SCALE);
        fsr_reading[ch] = reading[ch];
    }
    if (tare_left != 0U) {
        tare(reading);
        return;
    }
    bool changed = false;
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        if (used(ch) && check(ch, reading[ch])) { changed = true; }
    }
    if (changed) { show(); }
}

// CCU40 slice 0 (unused by design.modus) interrupts FSR_TICK_HZ times a second.
static void start_timer(void)
{
    static const XMC_CCU4_SLICE_COMPARE_CONFIG_t config = {
        .timer_mode = XMC_CCU4_SLICE_TIMER_COUNT_MODE_EA,
        .monoshot = XMC_CCU4_SLICE_TIMER_REPEAT_MODE_REPEAT,
        .prescaler_initval = XMC_CCU4_SLICE_PRESCALER_64,
    };
    const uint32_t period = XMC_SCU_CLOCK_GetCcuClockFrequency() / 64U / FSR_TICK_HZ;

    XMC_CCU4_Init(CCU40, XMC_CCU4_SLICE_MCMS_ACTION_TRANSFER_PR_CR);
    XMC_CCU4_StartPrescaler(CCU40);
    XMC_CCU4_SLICE_CompareInit(CCU40_CC40, &config);
    XMC_CCU4_SLICE_SetTimerPeriodMatch(CCU40_CC40, (uint16_t)(period - 1U));
    XMC_CCU4_SLICE_SetTimerCompareMatch(CCU40_CC40, 0U);
    XMC_CCU4_EnableShadowTransfer(CCU40, XMC_CCU4_SHADOW_TRANSFER_SLICE_0 |
                                         XMC_CCU4_SHADOW_TRANSFER_PRESCALER_SLICE_0);
    XMC_CCU4_SLICE_EnableEvent(CCU40_CC40, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH);
    XMC_CCU4_SLICE_SetInterruptNode(CCU40_CC40, XMC_CCU4_SLICE_IRQ_ID_PERIOD_MATCH, XMC_CCU4_SLICE_SR_ID_0);
    NVIC_SetPriority(CCU40_0_IRQn, FSR_TICK_PRIORITY);
    NVIC_EnableIRQ(CCU40_0_IRQn);
    XMC_CCU4_EnableClock(CCU40, 0U);
    XMC_CCU4_SLICE_StartTimer(CCU40_CC40);
}

static void report(void)
{
    say("FSRs at rest:");
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) { say(" %u", (unsigned)fsr_rest[ch]); }
    say(" of 4095. Contact above");
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        if (used(ch)) { say(" %u", (unsigned)level[ch].contact); } else { say(" --"); }
    }
    say(", released at or below");
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        if (used(ch)) { say(" %u", (unsigned)level[ch].release); } else { say(" --"); }
    }
    say(", each for %u ms. Button 1 takes the resting readings again.\n", (unsigned)FSR_HOLD_MS);
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        if (!used(ch)) {
            say("FSR %u is not used: it rests at %u, too near 4095 to show contact "
                "(pin floating, or its divider reversed?)\n", ch + 1U, (unsigned)fsr_rest[ch]);
        } else if (tare_high[ch] > level[ch].release) {
            say("FSR %u read %u to %u at rest: touched, or a loose wire? "
                "Press button 1 with nothing touching.\n", ch + 1U, (unsigned)tare_low[ch], (unsigned)tare_high[ch]);
        }
    }
}

void fsr_init(void)
{
    // The longest sample phase, so each FSR's divider charges the ADC fully and
    // no reading carries over from the channel converted before it.
    XMC_VADC_GROUP_CLASS_t class0 = vadc_0_0_iclass_0;
    class0.sample_time_std_conv = FSR_SAMPLE_TIME;
    XMC_VADC_GROUP_InputClassInit(VADC_G0, class0, XMC_VADC_GROUP_CONV_STD, VADC_G0_ICLASS_0);
    XMC_VADC_GROUP_ScanTriggerConversion(VADC_G0);

    start_tare();
    start_timer();
    // A busy wait, not __WFI(): in sleep mode the CCU clock stops (SCU SLEEPCR),
    // and with it the timer that would wake the CPU.
    for (uint32_t waited = 0U; tare_left != 0U && waited < 2U * FSR_TARE_MS; ++waited) { XMC_Delay(1U); }
    if (tare_left != 0U) {
        // Never hang the demo on the FSRs.
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
        say("FSRs not checked: their 1 ms timer (CCU40) isn't running\n");
        return;
    }
    report();
}
