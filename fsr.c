#include "XMC4700.h"
#include "cybsp.h"
#include "xmc_vadc.h"
#include "fsr.h"

volatile fsr_state_t fsr_state = FSR_NO_CONTACT;
volatile uint8_t     fsr_contact_count = 0;
volatile uint8_t     fsr_contact_mask  = 0;

void fsr_init(void){
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 0, XMC_VADC_SR_GROUP_SR0);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 1, XMC_VADC_SR_GROUP_SR0);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 2, XMC_VADC_SR_GROUP_SR0);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 3, XMC_VADC_SR_GROUP_SR0);
    XMC_VADC_GROUP_ChannelSetEventInterruptNode(VADC_G0, 4, XMC_VADC_SR_GROUP_SR0);
    NVIC_SetPriority(VADC_G0_SR0_IRQN, 0x01);
    NVIC_EnableIRQ(VADC_G0_SR0_IRQN);
    XMC_VADC_GROUP_ScanTriggerConversion(VADC_G0);
}

// Runs when all 5 FSRs are in contact -> turns on the "object held" LED
void fsr_object_held(void){
    XMC_GPIO_SetOutputHigh(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
}

// Two triggers per channel
// 1. reading went above the boundary  (channel set to OUTBOUND) -> contact made
// 2. reading went back below the boundary (channel set to INBOUND)  -> contact lost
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

            // INBOUND means the interrupt fires when the VADC count for this channel goes between (0 and 400)
            XMC_VADC_GROUP_ChannelTriggerEventGenCriteria(VADC_G0, ch, XMC_VADC_CHANNEL_EVGEN_INBOUND);
        } else {
            // went back below the boundary -> wait for it to go over again
            fsr_contact_mask &= (uint8_t)~(1U << ch);
            fsr_contact_count--;

            // OUTBOUND means the interrupt fires when the VADC count for this channel exceeds 400
            XMC_VADC_GROUP_ChannelTriggerEventGenCriteria(VADC_G0, ch, XMC_VADC_CHANNEL_EVGEN_OUTBOUND);
        }

        XMC_VADC_GROUP_ChannelClearEvent(VADC_G0, ch);
    }

    // State machine
    if (fsr_contact_count == 0){
        // no FSRs in contact -> both LEDs off
        fsr_state = FSR_NO_CONTACT;
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN);
        XMC_GPIO_SetOutputLow(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN);
    } else if (fsr_contact_count >= FSR_NUM){
        // all 5 FSRs in contact -> object held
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
