#ifndef XBEE_H
#define XBEE_H


// This is for just sending the movement target for the arm
#define TAR_PKT_S0          0xFF
#define TAR_PKT_S1          0xBB    
#define TAR_DATA_LEN        12
#define TAR_PKT_LEN         15
#define CRC_CONST           0x07


#include <stdint.h>
#include "pixy.h"
#include "pixy_to_arm.h"

// Enable the XBee UART transmit buffer interrupt
void xbee_tx_init(void);

// CRC-8 
uint8_t calc_crc(const uint8_t *data, int n);

// Send target x_y_z movements. 
// Each new movement is dependent on the initial position.
int send_tar(const target *tar_data);


#endif
