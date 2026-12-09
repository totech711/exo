#include "XMC4700.h"
#include "cybsp.h"
#include "xmc_vadc.h"
#include "fsr.h"

#if FSR_CONTACT_COUNTS < 1 || FSR_CONTACT_COUNTS > 4094
#error "FSR_CONTACT_COUNTS must be from 1 to 4094 (ADC counts of 4095)"
#endif
#if FSR_RELEASE_COUNTS >= FSR_CONTACT_COUNTS
#error "FSR_RELEASE_COUNTS must be below FSR_CONTACT_COUNTS"
#endif

volatile fsr_state_t fsr_state = FSR_NO_CONTACT;
volatile uint8_t     fsr_contact_count = 0;
volatile uint8_t     fsr_contact_mask  = 0;

// Switches a channel to wait for contact (OUTBOUND: above the group's upper
// boundary, FSR_CONTACT_COUNTS) or for release (INBOUND: 0..global boundary 0,
// FSR_RELEASE_COUNTS). Events are off while the boundary changes, so an event raised
// afterwards is a real one in the new mode.
static void wait_for(uint32_t ch, XMC_VADC_CHANNEL_EVGEN_t criteria, XMC_VADC_CHANNEL_BOUNDARY_t upper){
    XMC_VADC_GROUP_ChannelClearEvent(VADC_G0, ch);
    XMC_VADC_GROUP_ChannelTriggerEventGenCriteria(VADC_G0, ch, XMC_VADC_CHANNEL_EVGEN_NEVER);
    XMC_VADC_GROUP_ChannelSetBoundarySelection(VADC_G0, ch, XMC_VADC_BOUNDARY_SELECT_UPPER_BOUND, upper);
    XMC_VADC_GROUP_ChannelTriggerEventGenCriteria(VADC_G0, ch, criteria);
}

void fsr_init(void){
    // The group's upper boundary is the contact threshold (replacing the 400 in
    // design.modus); its lower one stays 0. Only the FSR channels use group 0.
    XMC_VADC_GROUP_SetBoundaries(VADC_G0, VADC_G0_LOWER_BOUND_VALUE, FSR_CONTACT_COUNTS);
    // Global boundary 0 is the release threshold; nothing else on this board uses it.
    XMC_VADC_GLOBAL_SetBoundaries(VADC, FSR_RELEASE_COUNTS, 0U);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 0, XMC_VADC_SR_GROUP_SR0);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 1, XMC_VADC_SR_GROUP_SR0);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 2, XMC_VADC_SR_GROUP_SR0);
    NVIC_SetPriority(VADC_G0_SR0_IRQN, 0x01);
    NVIC_EnableIRQ(VADC_G0_SR0_IRQN);
    XMC_VADC_GROUP_ScanTriggerConversion(VADC_G0);
}

// Runs when all FSR_NUM FSRs are in contact -> turns on the "object held" LED
void fsr_object_held(void){
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
}

// Two triggers per channel
// 1. reading went above the contact boundary (channel set to OUTBOUND) -> contact made
// 2. reading fell to the release threshold (channel set to INBOUND)    -> contact lost
// The channels are switching btw interrupt triggers
void VADC_G0_SR0_INTERRUPT_HANDLER(void){

    uint32_t events = XMC_VADC_GROUP_ChannelGetAssertedEvents(VADC_G0);

    for (uint32_t ch = 0; ch < FSR_NUM; ch++){

        // Check if this chanel triggered the event
        if (!(events & (1U << ch))){ continue; }


        if (!(fsr_contact_mask & (1U << ch))){
            // went over the boundary -> wait for it to go back below
            fsr_contact_mask |= (uint8_t)(1U << ch);
            fsr_contact_count++;

            // INBOUND with the release threshold: the interrupt fires when the VADC count for this channel is 0..FSR_RELEASE_COUNTS
            wait_for(ch, XMC_VADC_CHANNEL_EVGEN_INBOUND, XMC_VADC_CHANNEL_BOUNDARY_GLOBAL_BOUND0);
        } else {
            // went back below the boundary -> wait for it to go over again
            fsr_contact_mask &= (uint8_t)~(1U << ch);
            fsr_contact_count--;

            // OUTBOUND with the contact boundary: the interrupt fires when the VADC count for this channel exceeds FSR_CONTACT_COUNTS
            wait_for(ch, XMC_VADC_CHANNEL_EVGEN_OUTBOUND, XMC_VADC_CHANNEL_BOUNDARY_GROUP_BOUND1);
        }
    }

    // State machine
    if (fsr_contact_count == 0){
        // no FSRs in contact -> both LEDs off
        fsr_state = FSR_NO_CONTACT;
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    } else if (fsr_contact_count >= FSR_NUM){
        // all FSR_NUM FSRs in contact -> object held
        fsr_state = FSR_OBJECT_HELD;
        XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        fsr_object_held();
    } else {
        // some FSRs in contact -> object not held anymore
        fsr_state = FSR_CONTACT_MADE;
        XMC_GPIO_SetOutputHigh(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    }
}
