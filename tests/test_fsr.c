/* modules/fsr.c on the host: a stand-in ADC converts each FSR channel, raises
   the channel event the way the VADC does and calls the group 0 interrupt; the
   test checks the contact state and the LEDs.

   Each channel's band runs from the group's lower boundary (0) to its selected
   upper boundary: the group's (FSR_CONTACT_COUNTS, which fsr_init() sets in
   place of design.modus's 400) or global boundary 0 (the release threshold).
   OUTBOUND raises an event above the band, INBOUND inside it. */
#include "fsr.h"
#include "cybsp.h"
#include "xmc_vadc.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define CONTACT FSR_CONTACT_COUNTS
#define RELEASE FSR_RELEASE_COUNTS
#define BETWEEN ((CONTACT + RELEASE) / 2U)

VADC_G_TypeDef test_vadc_g0;
VADC_GLOBAL_TypeDef test_vadc;

static XMC_VADC_CHANNEL_EVGEN_t criteria[8];
static XMC_VADC_CHANNEL_BOUNDARY_t upper[8];
static uint32_t global_bound[2] = {0U, 0U};
static uint32_t group_bound[2] = {VADC_G0_LOWER_BOUND_VALUE, VADC_G0_UPPER_BOUND_VALUE};    /* as design.modus starts it */
static int node[8];
static uint32_t asserted;
static bool led[10];
static bool irq_enabled;
static unsigned irq_priority = 99U;
static int scan_started;
static int interrupts;
static int failures;

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); failures++; } } while (0)

void XMC_GPIO_SetOutputHigh(int port, uint8_t pin) { CHECK(port == 5); led[pin] = true; }
void XMC_GPIO_SetOutputLow(int port, uint8_t pin) { CHECK(port == 5); led[pin] = false; }
void NVIC_SetPriority(int irq, unsigned priority) { CHECK(irq == VADC_G0_SR0_IRQN); irq_priority = priority; }
void NVIC_EnableIRQ(int irq) { CHECK(irq == VADC_G0_SR0_IRQN); irq_enabled = true; }

void XMC_VADC_GLOBAL_SetBoundaries(VADC_GLOBAL_TypeDef *global, uint32_t boundary0, uint32_t boundary1)
{
    CHECK(global == VADC);
    global_bound[0] = boundary0;
    global_bound[1] = boundary1;
}
void XMC_VADC_GROUP_SetBoundaries(VADC_G_TypeDef *group, uint32_t boundary0, uint32_t boundary1)
{
    CHECK(group == VADC_G0 && !irq_enabled);
    group_bound[0] = boundary0;
    group_bound[1] = boundary1;
}
void XMC_VADC_GROUP_ChannelSetBoundarySelection(VADC_G_TypeDef *group, uint32_t ch,
                                                XMC_VADC_BOUNDARY_SELECT_t which,
                                                XMC_VADC_CHANNEL_BOUNDARY_t selection)
{
    CHECK(group == VADC_G0 && ch < 8U);
    CHECK(which == XMC_VADC_BOUNDARY_SELECT_UPPER_BOUND);
    /* A conversion landing mid-switch must not raise an event for the wrong band. */
    CHECK(criteria[ch] == XMC_VADC_CHANNEL_EVGEN_NEVER);
    CHECK((asserted & (1U << ch)) == 0U);
    upper[ch] = selection;
}
void XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G_TypeDef *group, uint32_t ch, XMC_VADC_SR_t sr)
{
    CHECK(group == VADC_G0 && ch < 8U);
    node[ch] = (int)sr;
}
void XMC_VADC_GROUP_ScanTriggerConversion(VADC_G_TypeDef *group) { CHECK(group == VADC_G0); scan_started++; }
uint32_t XMC_VADC_GROUP_ChannelGetAssertedEvents(VADC_G_TypeDef *group) { CHECK(group == VADC_G0); return asserted; }
void XMC_VADC_GROUP_ChannelTriggerEventGenCriteria(VADC_G_TypeDef *group, uint32_t ch,
                                                   XMC_VADC_CHANNEL_EVGEN_t value)
{
    CHECK(group == VADC_G0 && ch < 8U);
    criteria[ch] = value;
}
void XMC_VADC_GROUP_ChannelClearEvent(VADC_G_TypeDef *group, uint32_t ch)
{
    CHECK(group == VADC_G0 && ch < 8U);
    asserted &= ~(1U << ch);
}

static uint32_t upper_value(unsigned ch)
{
    switch (upper[ch]) {
    case XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND0: return group_bound[0];
    case XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND1: return group_bound[1];
    case XMC_VADC_CHANNEL_BOUNDARY_GLOBAL_BOUND0: return global_bound[0];
    case XMC_VADC_CHANNEL_BOUNDARY_GLOBAL_BOUND1: return global_bound[1];
    }
    return 0U;
}

static bool raises_event(unsigned ch, unsigned reading)
{
    bool inside = reading <= upper_value(ch);
    return (criteria[ch] == XMC_VADC_CHANNEL_EVGEN_INBOUND && inside) ||
           (criteria[ch] == XMC_VADC_CHANNEL_EVGEN_OUTBOUND && !inside);
}

/* One scan: each channel converts its reading; one interrupt serves every
   event raised in it, as when conversions land before the ISR runs. */
static void scan(unsigned r0, unsigned r1, unsigned r2)
{
    const unsigned readings[FSR_NUM] = {r0, r1, r2};
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        if (raises_event(ch, readings[ch])) { asserted |= 1U << ch; }
    }
    if (asserted != 0U && irq_enabled) {
        interrupts++;
        VADC_G0_SR0_INTERRUPT_HANDLER();
    }
}

static void expect(fsr_state_t state, uint8_t count, uint8_t mask, bool led1, bool led2)
{
    CHECK(fsr_state == state);
    CHECK(fsr_contact_count == count);
    CHECK(fsr_contact_mask == mask);
    CHECK(led[CYBSP_USER_LED1_PIN] == led1);
    CHECK(led[CYBSP_USER_LED2_PIN] == led2);
    CHECK(asserted == 0U);  /* every handled event is cleared */
    for (unsigned ch = 0; ch < FSR_NUM; ++ch) {
        bool touching = (mask & (1U << ch)) != 0U;
        CHECK(criteria[ch] == (touching ? XMC_VADC_CHANNEL_EVGEN_INBOUND : XMC_VADC_CHANNEL_EVGEN_OUTBOUND));
        CHECK(upper[ch] == (touching ? XMC_VADC_CHANNEL_BOUNDARY_GLOBAL_BOUND0 : XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND1));
    }
}

int main(void)
{
    for (unsigned ch = 0; ch < 8U; ++ch) {
        /* As design.modus starts them: wait for contact against the group's upper boundary. */
        criteria[ch] = XMC_VADC_CHANNEL_EVGEN_OUTBOUND;
        upper[ch] = XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND1;
        node[ch] = -1;
    }

    fsr_init();
    CHECK(global_bound[0] == RELEASE && RELEASE < CONTACT);
    CHECK(group_bound[0] == 0U && group_bound[1] == CONTACT);   /* design.modus's 400 replaced */
    CHECK(node[0] == XMC_VADC_SR_GROUP_SR0 && node[1] == XMC_VADC_SR_GROUP_SR0 && node[2] == XMC_VADC_SR_GROUP_SR0);
    CHECK(node[3] == -1);
    CHECK(irq_enabled && irq_priority == 1U && scan_started == 1);
    CHECK(FSR_ALL == 7U);

    scan(100, 0, CONTACT);
    CHECK(interrupts == 0);  /* the contact boundary itself is still "no contact" */
    expect(FSR_NO_CONTACT, 0, 0, false, false);

    scan(600, 0, CONTACT);
    CHECK(interrupts == 1);
    expect(FSR_CONTACT_MADE, 1, 1, true, false);

    /* Hovering around the contact threshold, or anywhere above the release
       threshold, stays in contact without another interrupt. */
    for (unsigned i = 0; i < 100U; ++i) {
        scan(i % 2U ? CONTACT - 5U : CONTACT + 5U, 0, 0);
        scan(BETWEEN, 0, 0);
        scan(RELEASE + 1U, 0, 0);
    }
    CHECK(interrupts == 1);
    expect(FSR_CONTACT_MADE, 1, 1, true, false);

    scan(RELEASE, 0, 0);  /* the release threshold itself releases */
    CHECK(interrupts == 2);
    expect(FSR_NO_CONTACT, 0, 0, false, false);

    /* Released: back above the release threshold isn't contact until past the
       contact threshold. */
    for (unsigned i = 0; i < 100U; ++i) {
        scan(i % 2U ? RELEASE - 5U : RELEASE + 5U, BETWEEN, CONTACT);
    }
    CHECK(interrupts == 2);
    expect(FSR_NO_CONTACT, 0, 0, false, false);

    scan(CONTACT + 1U, 700, 4095);  /* three fingers in one interrupt */
    CHECK(interrupts == 3);
    expect(FSR_OBJECT_HELD, 3, 7, true, true);

    scan(CONTACT + 1U, 50, 4095);
    expect(FSR_CONTACT_MADE, 2, 5, true, false);

    scan(BETWEEN, 500, 4095);  /* finger 1 back; finger 0 above release stays */
    expect(FSR_OBJECT_HELD, 3, 7, true, true);

    scan(0, 0, 0);
    expect(FSR_NO_CONTACT, 0, 0, false, false);
    scan(0, 0, 0);
    CHECK(interrupts == 6);

    if (failures != 0) { return EXIT_FAILURE; }
    printf("PASS test_fsr (contact above %u, release at %u or below)\n", CONTACT, RELEASE);
    return EXIT_SUCCESS;
}
