#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "library/finger_packet.h"

/* The 16-bit sum of bytes[2 .. len - 2), written into the last two bytes. */
static void set_checksum(uint8_t *bytes, size_t len)
{
    uint16_t sum = 0;
    for (size_t i = 2; i < len - 2U; i++) { sum += bytes[i]; }
    bytes[len - 2U] = (uint8_t)(sum & 0xFF);
    bytes[len - 1U] = (uint8_t)(sum >> 8);
}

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
    finger_packet_t in = { .seq = 200, .valid = 0x15 | FINGER_PKT_ROLL | FINGER_PKT_PITCH,
                           .closure = { 0, 250, 500, 750, 1000 }, .roll_ddeg = -1234, .pitch_ddeg = 456 }, out;

    /* Layout: A5 5A 46 seq 0F valid, five little-endian closures, roll, pitch,
       checksum. */
    assert(finger_packet_encode(&in, bytes) == FINGER_PKT_SIZE && FINGER_PKT_SIZE == 22U);
    assert(bytes[0] == 0xA5 && bytes[1] == 0x5A && bytes[2] == 0x46 && bytes[3] == 200 && bytes[4] == 15);
    assert(bytes[5] == 0x75 && bytes[8] == (250 & 0xFF) && bytes[9] == (250 >> 8) && bytes[14] == (1000 & 0xFF));
    assert(bytes[16] == (uint8_t)(-1234 & 0xFF) && bytes[17] == (uint8_t)((uint16_t)-1234 >> 8));
    assert(bytes[18] == (456 & 0xFF) && bytes[19] == (456 >> 8));
    uint16_t sum = 0;
    for (unsigned i = 2; i < FINGER_PKT_SIZE - 2U; i++) { sum += bytes[i]; }
    assert(bytes[20] == (sum & 0xFF) && bytes[21] == (sum >> 8));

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

    /* A packet from older glove firmware (len 11, no roll or pitch): the
       fingers are read, with no roll or pitch. */
    uint8_t old[18] = { 0xA5, 0x5A, 0x46, 7, 11, 0x1F, 0xE8, 0x03, 0, 0, 0xF4, 0x01, 0, 0, 0, 0 };
    set_checksum(old, sizeof(old));
    finger_parser_reset(&parser);
    assert(feed(&parser, old, sizeof(old), &out) == 1U);
    assert(out.seq == 7 && out.valid == FINGER_ALL_VALID && out.closure[0] == 1000U && out.closure[2] == 500U);
    assert(out.roll_ddeg == 0 && out.pitch_ddeg == 0);
    /* Roll and pitch flags in an old packet are not trusted. */
    old[5] = 0x7F;
    set_checksum(old, sizeof(old));
    assert(feed(&parser, old, sizeof(old), &out) == 1U && out.valid == FINGER_ALL_VALID);

    /* Roll without pitch: pitch reads 0 whatever was sent. */
    in.valid = 0x01 | FINGER_PKT_ROLL;
    finger_packet_encode(&in, bytes);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U);
    assert(out.valid == (0x01 | FINGER_PKT_ROLL) && out.roll_ddeg == -1234 && out.pitch_ddeg == 0);
    in.valid = 0x15 | FINGER_PKT_ROLL | FINGER_PKT_PITCH;
    finger_packet_encode(&in, bytes);

    /* Roll and pitch beyond their range: sent as the nearest end; received
       ones are dropped. */
    in.roll_ddeg = 2500;
    in.pitch_ddeg = -1000;
    finger_packet_encode(&in, bytes);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U && out.roll_ddeg == 1800 && out.pitch_ddeg == -900);
    bytes[16] = (uint8_t)(1801 & 0xFF); bytes[17] = (uint8_t)(1801 >> 8);
    set_checksum(bytes, sizeof(bytes));
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 0U);
    in.roll_ddeg = -1234;
    in.pitch_ddeg = 456;
    finger_packet_encode(&in, bytes);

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
    set_checksum(bytes, sizeof(bytes));
    finger_parser_reset(&parser);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 0U);

    /* The unused top valid bit is cleared. */
    in.closure[0] = 0;
    in.valid = 0xFF;
    finger_packet_encode(&in, bytes);
    assert(feed(&parser, bytes, sizeof(bytes), &out) == 1U);
    assert(out.valid == (FINGER_ALL_VALID | FINGER_PKT_ROLL | FINGER_PKT_PITCH));

    printf("PASS: finger packet layout with roll and pitch, checksum, resync, corruption, older 11-byte "
           "packets, camera packets, limits\n");
    return 0;
}
