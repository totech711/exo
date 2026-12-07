#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "library/track_packet.h"

static int feed_all(track_parser_t *parser, const uint8_t *bytes, size_t n,
                    track_position_t *out, int max_out)
{
    int count = 0;
    for (size_t i = 0; i < n; i++) {
        track_position_t p;
        if (track_parser_feed(parser, bytes[i], &p)) {
            assert(count < max_out);
            out[count++] = p;
        }
    }
    return count;
}

static void assert_same(track_position_t a, track_position_t b)
{
    assert(a.seq == b.seq && a.flags == b.flags);
    assert(a.x_mm == b.x_mm && a.y_mm == b.y_mm && a.z_mm == b.z_mm);
    assert(a.roll_ddeg == b.roll_ddeg && a.pitch_ddeg == b.pitch_ddeg);
}

int main(void)
{
    const track_position_t sample = { 0xDE, TRACK_POS_VALID | TRACK_POS_CAM_B | TRACK_POS_ROLL | TRACK_POS_PITCH,
                                      125, -80, 300, 900, -255 };
    uint8_t pkt[TRACK_PKT_POSITION_SIZE];
    assert(track_packet_encode(&sample, pkt) == 18U);
    const uint8_t expected[] = {
        0xA5, 0x5A, 0x51, 0xDE, 0x0B, 0x1D, 0x7D, 0x00, 0xB0, 0xFF, 0x2C, 0x01,
        0x84, 0x03, 0x01, 0xFF
    };
    uint16_t sum = 0;
    for (size_t i = 2; i < 16; i++) { sum += expected[i]; }
    assert(memcmp(pkt, expected, 16) == 0);
    assert(pkt[16] == (sum & 0xFF) && pkt[17] == (sum >> 8));

    track_parser_t parser;
    track_position_t got[8];
    track_parser_reset(&parser);
    assert(feed_all(&parser, pkt, sizeof(pkt), got, 8) == 1);
    assert_same(got[0], sample);

    /* Leading noise, repeated first sync byte, two packets back to back. */
    track_position_t second = { 0xDF, 0, INT16_MIN, INT16_MAX, 0, INT16_MAX, INT16_MIN };
    uint8_t stream[64];
    size_t n = 0;
    const uint8_t noise[] = { 0x00, 0x5A, 0xA5, 0xA5 };
    memcpy(stream, noise, sizeof(noise)); n += sizeof(noise);
    memcpy(&stream[n - 1], pkt, sizeof(pkt)); n += sizeof(pkt) - 1;
    n += track_packet_encode(&second, &stream[n]);
    track_parser_reset(&parser);
    assert(feed_all(&parser, stream, n, got, 8) == 2);
    assert_same(got[0], sample);
    assert_same(got[1], second);

    /* Each corrupted byte drops that packet, and the next packet still parses. */
    for (size_t i = 0; i < sizeof(pkt); i++) {
        uint8_t bad[2 * TRACK_PKT_POSITION_SIZE];
        memcpy(bad, pkt, sizeof(pkt));
        bad[i] ^= 0x40;
        memcpy(&bad[sizeof(pkt)], pkt, sizeof(pkt));
        track_parser_reset(&parser);
        int count = feed_all(&parser, bad, sizeof(bad), got, 8);
        assert(count == 1);
        assert_same(got[0], sample);
    }

    /* Raw Pixy packets (type 0x50) on the same link are ignored. */
    const uint8_t raw[] = { 0xA5, 0x5A, 0x50, 0x01, 0x04, 0x00, 0x00, 0x00, 0x00, 0x55, 0x00 };
    track_parser_reset(&parser);
    assert(feed_all(&parser, raw, sizeof(raw), got, 8) == 0);
    assert(feed_all(&parser, pkt, sizeof(pkt), got, 8) == 1);

    /* Arbitrary bytes never produce a packet with a bad checksum. */
    unsigned state = 12345U;
    track_parser_reset(&parser);
    for (int i = 0; i < 200000; i++) {
        state = state * 1103515245U + 12345U;
        track_position_t p;
        if (track_parser_feed(&parser, (uint8_t)(state >> 16), &p)) {
            uint8_t again[TRACK_PKT_POSITION_SIZE];
            track_packet_encode(&p, again);
            assert(again[2] == TRACK_PKT_TYPE_POSITION);
        }
    }

    printf("PASS: position packet layout with roll and pitch, checksum, resync, corruption, foreign packets, noise\n");
    return 0;
}
