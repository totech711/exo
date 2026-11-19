/******************************************************************************
* File Name:   helper.c
*
* Description: Glove utility functions: printf over the debug UART, a busy-wait
*              delay, and Pixy camera result printing.
*
*****************************************************************************/

#include <stdio.h>
#include "cybsp.h"
#include "helper.h"

// Printf support: port printf() to CYBSP_DEBUG_UART (from "Adding Printf Capability
// to your XMC Application"). Needs -u _printf_float in LDFLAGS for %f to work.
int _write(int file, char *ptr, int len)
{
   (void)file;
   for (int i = 0; i < len; i++){
       if (ptr[i] == '\n'){
           XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, '\r');
       }
       XMC_UART_CH_Transmit(CYBSP_DEBUG_UART_HW, ptr[i]);
   }
   return len;
}

void delay_ms(uint32_t ms)
{
    for (volatile uint32_t i = 0; i < ms * 20000U; i++);
}

void print_cam(char name, int r, const pixy_block_t *b)
{
    if (r == 1)      printf("%c: x=%3u y=%3u", name, b->x, b->y);
    else if (r == 0) printf("%c: no object  ", name);
    else if (r == 2) printf("%c: busy       ", name);
    else             printf("%c: err %-4d   ", name, r);
}

/* [] END OF FILE */
