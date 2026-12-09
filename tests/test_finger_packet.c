#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "library/finger_packet.h"

static unsigned feed(finger_parser_t *parser, const uint8_t *bytes, size_t len, finger_packet_t *out)
{
    unsigned complete = 0;
    for (size_t i = 0; i < len; i++) {
        bool done = finger_parser_feed(parser, bytes[i], out);
        if (done) { assert(i + 1U == len || complete == 0U); complete++; }
    }
    return complete;
}

int main(void)
{
    finger_parser_t parser;
    finger_parser_reset(&parser);
    uint8_t bytes[FINGER_PKT_SIZE];
    finger_packet_t in = { .seq = 200, .valid = 0x15, .closure = { 0, 250, 500, 750, 1000 } }, out;

    /* Layout: A5 5A 46 seq 0B valid, five little-endian closures, checksum. */
    assert(finger_packet_encode(&in, bytes) == FINGER_PKT_SIZE && FINGER_PKT_SIZE == 18U);
    assert(bytes[0] == 0xA5 && bytes[1] == 0x5A && bytes[2] == 0x46 && bytes[3] == 200 && bytes[4] == 11);
    assert(bytes[5] == 0x15 && bytes[8] == (250 & 0xFF) && bytes[9] == (250 >> 8) && bytes[14] == (1000 & 0xFF));
    uint16_t sum = 0;
    for (unsigned i = 2; i < FINGER_PKT_SIZE - 2U; i++) { sum += bytes[i]; }
    assert(bytes[16] == (sum & 0xFF) && bytes[17] == (sum >> 8));

    /* Round trip, completing on the last byte. */
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U && memcmp(&in, &out, sizeof(in)) == 0);

    /* Noise, a stray sync byte and a cut-off packet before it: still found. */
    const uint8_t noise[] = { 0x00, 0xA5, 0xA5, 0x5A, 0x46, 0x01, 0xFF, 0x13, 0xA5 };
    memset(&out, 0, sizeof(out));
    feed(&parser, noise, sizeof(noise), &out);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U && out.closure[4] == 1000U);

    /* Corrupted payload or checksum: dropped. */
    for (unsigned i = 5; i < FINGER_PKT_SIZE; i++) {
        uint8_t bad[FINGER_PKT_SIZE];
        memcpy(bad, bytes, sizeof(bad));
        bad[i] ^= 0x10;
        finger_parser_reset(&parser);
        assert(feed(&parser, bad, sizeof(bad), &out) == 0U);
    }

    /* The camera's position packet (type 0x51, len 7) is ignored, then a
       finger packet right after it is read. */
    const uint8_t position[] = { 0xA5, 0x5A, 0x51, 0x07, 0x07, 0x01, 0x75, 0x00, 0x00, 0x00, 0x2B, 0x00, 0xF2, 0x00 };
    finger_parser_reset(&parser);
    assert(feed(&parser, position, sizeof(position), &out) == 0U);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U);

    /* Closures above FINGER_CLOSED: sent as closed; received ones are dropped. */
    in.closure[0] = 1500;
    finger_packet_encode(&in, bytes);
    assert(bytes[6] == (1000 & 0xFF) && bytes[7] == (1000 >> 8));
    bytes[6] = 0xE9; bytes[7] = 0x03;           /* 1001, with a matching checksum */
    sum = 0;
    for (unsigned i = 2; i < FINGER_PKT_SIZE - 2U; i++) { sum += bytes[i]; }
    bytes[16] = (uint8_t)(sum & 0xFF); bytes[17] = (uint8_t)(sum >> 8);
    finger_parser_reset(&parser);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 0U);

    /* Valid bits above the five fingers are cleared. */
    in.closure[0] = 0;
    in.valid = 0xFF;
    finger_packet_encode(&in, bytes);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U && out.valid == FINGER_ALL_VALID);

    printf("PASS: finger packet layout, checksum, resync, corruption, camera packets, limits\n");
    return 0;
}
