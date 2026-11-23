#include "cybsp.h"
#include "cy_utils.h"
#include "pixy.h"

#define SPI_CH XMC_SPI1_CH0

#define PIXY_SYNC_TRIES 100

#define PIXY_TYPE_ERROR   3
#define PIXY_TYPE_BLOCKS  33
#define PIXY_BLOCK_SIZE   14
#define PIXY_MARKER_SIG 4

typedef struct {
    XMC_GPIO_PORT_t *port;
    uint8_t pin;
} pixy_ss_t;

// Keep track of port and pin
static const pixy_ss_t pixy_ss[PIXY_NUM_CAMS] = {
    { XMC_GPIO_PORT0, 0U },     // camera A: P0.0
    { XMC_GPIO_PORT0, 10U },    // camera B: P0.10
};


// What data needs to be sent to the pixy cam?
// This is per byte?
uint8_t spi_xfer(uint8_t cam, uint8_t out) {

    // Set CS to low to start 
    XMC_GPIO_SetOutputLow(pixy_ss[cam].port, pixy_ss[cam].pin);     // select camera

    // Both cameras use SPI1_CH0
    XMC_SPI_CH_Transmit(SPI_CH, out, XMC_SPI_CH_MODE_STANDARD);

    // wait until a word has arrived
    while (!(XMC_SPI_CH_GetStatusFlag(SPI_CH) &
            (XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
             XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION)));

    // clear all the flags
    XMC_SPI_CH_ClearStatusFlag(SPI_CH,
            XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
            XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);
    
    // Read from the SPI receive buffer 
    uint8_t in = XMC_SPI_CH_GetReceivedData(SPI_CH);
    
    // raise CS to high to end
    XMC_GPIO_SetOutputHigh(pixy_ss[cam].port, pixy_ss[cam].pin);    // deselect
    return in;
}   // send one byte, return the byte received

// Send a request packet
static void pixy_send(uint8_t cam, const uint8_t *buf, uint8_t len)
{
    for (int i = 0; i < len; i++) spi_xfer(cam, buf[i]);
}

// Read one response packet
// Returns payload length (>= 0) on success, or:
//   -1 = no sync found, -2 = payload too big for buffer, -3 = checksum mismatch
static int pixy_recv(uint8_t cam, uint8_t *type, uint8_t *payload, uint8_t max_len)
{
    // 1. Search for sync bytes 0xAF, 0xC1
    uint8_t prev = 0, cur;
    int tries = 0;
    while (1) {
        cur = spi_xfer(cam, 0x00);
        if (prev == 0xAF && cur == 0xC1) break;
        prev = cur;
        if (++tries > PIXY_SYNC_TRIES) return -1;
    }

    // 2. Header: type, length, 16-bit checksum (low byte first)
    *type        = spi_xfer(cam, 0x00);
    uint8_t len  = spi_xfer(cam, 0x00);
    uint16_t chk = spi_xfer(cam, 0x00);
    chk |= (uint16_t)spi_xfer(cam, 0x00) << 8;

    if (len > max_len) return -2;

    // 3. Payload, adding up each byte
    uint16_t sum = 0;
    for (int i = 0; i < len; i++) {
        payload[i] = spi_xfer(cam, 0x00);
        sum += payload[i];
    }

    // 4. Compare
    if (sum != chk) return -3;
    return len;
}

// Order of bytes from pixycam
// bytes 0-1 Sync
// byte 2 getBlocks request
// byte 3 Payload Length
// byte 4-5 signature map (use this to filter what objects are reported)

// Returns: 1 = marker seen, 0 = not seen, 2 = busy (no new frame), negative = error
int pixy_get_marker(uint8_t cam, pixy_block_t *b)
{
    // type 32 = getBlocks, len 2, signature map 0x01 (sig 1 only), max 1 block
    uint8_t req[] = { 0xAE, 0xC1, 0x20, 0x02, 1 << (PIXY_MARKER_SIG - 1), 0x01 };
    uint8_t type, payload[32];

    // 32 bytes per payload
    pixy_send(cam, req, sizeof(req));
    int n = pixy_recv(cam, &type, payload, sizeof(payload));
    if (n < 0) return n;                        

    if (type == PIXY_TYPE_ERROR) {
        if (n >= 1 && (int8_t)payload[0] == -2) return 2;   // busy
        return -4;                                          // some other Pixy error
    }
    if (type != PIXY_TYPE_BLOCKS) return -5;                // unexpected packet type

    if (n == 0) return 0;                                   // nothing detected
    if (n < PIXY_BLOCK_SIZE) return -6;                     // partial block, shouldn't happen

    // sigmap is 8 bit bitmask ()
    uint16_t sig = payload[0] | (payload[1] << 8);
    if (sig != PIXY_MARKER_SIG) return 0;                   // not our marker

    // horizontal center
    b->x     = payload[2] | (payload[3] << 8);

    // vertical center
    b->y     = payload[4] | (payload[5] << 8);

    // object width
    b->w     = payload[6] | (payload[7] << 8);

    // object height
    b->h     = payload[8] | (payload[9] << 8);

    // index is the object tracking ID
    b->index = payload[12];

    // how many frames of this object has been tracked
    b->age   = payload[13];

    return 1;
}


