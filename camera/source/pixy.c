#include "cybsp.h"
#include "cy_utils.h"
#include "pixy.h"

#define SPI_CH XMC_SPI1_CH0

#define PIXY_SYNC_TRIES 100

#define PIXY_TYPE_ERROR  3
#define PIXY_TYPE_BLOCKS 33
#define PIXY_BLOCK_SIZE  14
#define PIXY_MARKER_SIG  4

typedef struct {
    XMC_GPIO_PORT_t *port;
    uint8_t pin;
} pixy_ss_t;

static const pixy_ss_t pixy_ss[PIXY_NUM_CAMS] = {
    { XMC_GPIO_PORT0, 0 },     // camera A: P0.0
    { XMC_GPIO_PORT0, 10 },    // camera B: P0.10
};


// Send one byte, return the byte received
uint8_t spi_xfer(uint8_t cam, uint8_t out) {
    XMC_GPIO_SetOutputLow(pixy_ss[cam].port, pixy_ss[cam].pin);     // select camera

    XMC_SPI_CH_Transmit(SPI_CH, out, XMC_SPI_CH_MODE_STANDARD);

    while (!(XMC_SPI_CH_GetStatusFlag(SPI_CH) &
            (XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
             XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION)));
    XMC_SPI_CH_ClearStatusFlag(SPI_CH,
            XMC_SPI_CH_STATUS_FLAG_RECEIVE_INDICATION |
            XMC_SPI_CH_STATUS_FLAG_ALTERNATIVE_RECEIVE_INDICATION);

    uint8_t in = XMC_SPI_CH_GetReceivedData(SPI_CH);

    XMC_GPIO_SetOutputHigh(pixy_ss[cam].port, pixy_ss[cam].pin);    // deselect
    return in;
}   

// Send a request packet
static void pixy_send(uint8_t cam, const uint8_t *buf, uint8_t len)
{
    for (int i = 0; i < len; i++) spi_xfer(cam, buf[i]);
}

// Read one response packet
// Returns payload length (>= 0) on success, or PIXY_ERR_NO_SYNC / _TOO_BIG / _CHECKSUM
static int pixy_recv(uint8_t cam, uint8_t *type, uint8_t *payload, uint16_t max_len)
{
    // 1. Search for sync bytes 0xAF, 0xC1
    uint8_t prev = 0, cur;
    int tries = 0;
    while (1) {
        cur = spi_xfer(cam, 0x00);
        if (prev == 0xAF && cur == 0xC1) break;
        prev = cur;
        if (++tries > PIXY_SYNC_TRIES) return PIXY_ERR_NO_SYNC;
    }

    // 2. Header: type, length, 16-bit checksum (low byte first)
    *type        = spi_xfer(cam, 0x00);
    uint8_t len  = spi_xfer(cam, 0x00);
    uint16_t chk = spi_xfer(cam, 0x00);
    chk |= (uint16_t)spi_xfer(cam, 0x00) << 8;

    if (len > max_len) return PIXY_ERR_TOO_BIG;

    // 3. Payload, adding up each byte
    uint16_t sum = 0;
    for (int i = 0; i < len; i++) {
        payload[i] = spi_xfer(cam, 0x00);
        sum += payload[i];
    }

    // 4. Compare
    if (sum != chk) return PIXY_ERR_CHECKSUM;

    return len;
}

// Decode one 14-byte block (all fields little-endian, bytes 10-11 = angle, unused)
static void parse_block(const uint8_t *p, pixy_block_t *b)
{
    b->sig   = p[0]  | (p[1]  << 8);
    b->x     = p[2]  | (p[3]  << 8);
    b->y     = p[4]  | (p[5]  << 8);
    b->w     = p[6]  | (p[7]  << 8);
    b->h     = p[8]  | (p[9]  << 8);
    b->index = p[12];
    b->age   = p[13];
}


// Returns number of objects (>= 0), or a PIXY_ERR_* code
int pixy_get_blocks(uint8_t cam, uint8_t sigmap, pixy_block_t *out, uint8_t max_blocks)
{
    if (max_blocks > PIXY_MAX_BLOCKS) max_blocks = PIXY_MAX_BLOCKS;

    // type 32 = getBlocks, len 2, signature map, max blocks
    uint8_t req[] = { 0xAE, 0xC1, 0x20, 0x02, sigmap, max_blocks };
    uint8_t type, payload[PIXY_BLOCK_SIZE * PIXY_MAX_BLOCKS];

    pixy_send(cam, req, sizeof(req));
    int n = pixy_recv(cam, &type, payload, sizeof(payload));
    if (n < 0) return n;

    if (type == PIXY_TYPE_ERROR) {
        if (n >= 1 && (int8_t)payload[0] == -2) return PIXY_ERR_BUSY;
        return PIXY_ERR_PIXY;
    }
    if (type != PIXY_TYPE_BLOCKS) return PIXY_ERR_BAD_TYPE;
    if (n % PIXY_BLOCK_SIZE != 0) return PIXY_ERR_PARTIAL;

    // One response holds every object, 14 bytes each, sorted largest first
    int count = n / PIXY_BLOCK_SIZE;
    for (int i = 0; i < count; i++)
        parse_block(&payload[i * PIXY_BLOCK_SIZE], &out[i]);

    return count;
}


// Returns: 1 = marker seen, 0 = not seen, 2 = busy (no new frame), negative = error
int pixy_get_marker(uint8_t cam, pixy_block_t *b)
{
    int r = pixy_get_blocks(cam, PIXY_SIG(PIXY_MARKER_SIG), b, 1);
    if (r == PIXY_ERR_BUSY) return 2;
    if (r < 0) return r;
    return (r > 0 && b->sig == PIXY_MARKER_SIG) ? 1 : 0;
}


