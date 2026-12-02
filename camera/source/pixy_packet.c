#include "cybsp.h"
#include "pixy_packet.h"

static uint8_t clamp_u8(uint16_t v)
{
    return v > 255 ? 255 : (uint8_t)v;
}

void pixy_frame_update(uint8_t cam, uint8_t sigmap, pixy_cam_frame_t *frame)
{
    int r = pixy_get_blocks(cam, sigmap, frame->blocks, PIXY_MAX_BLOCKS);

    if (r >= 0) {
        frame->status = 0;
        frame->count  = (uint8_t)r;
    } 
    else if (r == PIXY_ERR_BUSY) {
        frame->status = PIXY_ERR_BUSY;   // keep previous blocks, mark stale
    } 
    else {
        frame->status = (int8_t)r;
        frame->count  = 0;
    }
}

size_t pixy_packet_pack(uint8_t seq, const pixy_cam_frame_t cams[PIXY_NUM_CAMS],
                        uint8_t *out, size_t cap)
{
    // Work out payload size first so we can check the buffer
    // (per camera: status + count bytes, then 6 bytes per object)
    size_t payload_len = 0;
    for (int c = 0; c < PIXY_NUM_CAMS; c++)
        payload_len += 2 + (size_t)cams[c].count * PIXY_PKT_OBJ_SIZE;

    // Bail if it won't fit in out[], or the length won't fit in the 1-byte len field
    size_t total = PIXY_PKT_HDR_SIZE + payload_len + PIXY_PKT_CHK_SIZE;
    if (total > cap || payload_len > 255) return 0;

    // Header: sync bytes so the receiver can find the start, then type, seq, len
    size_t i = 0;
    out[i++] = PIXY_PKT_SYNC0; out[i++] = PIXY_PKT_SYNC1;
    out[i++] = PIXY_PKT_TYPE;           // tells receiver this is a Pixy packet
    out[i++] = seq;                     // increments each packet, to spot drops
    out[i++] = (uint8_t)payload_len;

    // Payload: one section per camera
    for (int c = 0; c < PIXY_NUM_CAMS; c++) {
        out[i++] = (uint8_t)cams[c].status;   // 0 = fresh, negative = stale/error
        out[i++] = cams[c].count;             // number of objects that follow

        // One 6-byte entry per object seen by this camera
        for (int k = 0; k < cams[c].count; k++) {
            const pixy_block_t *b = &cams[c].blocks[k];
            out[i++] = (uint8_t)b->sig;       // color 1-7
            out[i++] = b->x & 0xFF;           // x low byte
            out[i++] = b->x >> 8;             // x high byte
            out[i++] = (uint8_t)b->y;         // y
            out[i++] = clamp_u8(b->w);        // width
            out[i++] = clamp_u8(b->h);        // height
        }
    }

    // Checksum over type...end of payload (skip 2 sync bytes)
    uint16_t sum = 0;
    for (size_t j = 2; j < i; j++) sum += out[j];
    out[i++] = sum & 0xFF;
    out[i++] = sum >> 8;

    return i;
}
