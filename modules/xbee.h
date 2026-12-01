#ifndef XBEE_H
#define XBEE_H

// This is for just receiving the movement target for the arm
#define TAR_PKT_S0          0xFF
#define TAR_PKT_S1          0xBB    
#define TAR_DATA_LEN        12
#define TAR_PKT_LEN         15
#define CRC_CONST           0x07

#include <stdint.h>

// x, y, z target displacement (mm) from the start position
typedef struct {
    float x_targ;
    float y_targ;
    float z_targ;
} xbee_target_t;

// enable the XBee UART receive interrupt
void xbee_rx_init(void);

// CRC-8 over n bytes
uint8_t calc_crc(const uint8_t *data, int n);

// *tar_rec_state starts at 0.
// returns 1 when a valid packet is completed and tar is updated, retun 0 if not
int rec_tar_byte(uint8_t *buffer, xbee_target_t *tar, int *tar_rec_state);

// Copy the newest valid target into tar.
// if a new packet has not changed return 0, otherwise return 1
int xbee_get_target(xbee_target_t *tar);

#endif
