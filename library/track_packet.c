#include "track_packet.h"

enum { WAIT_SYNC0, WAIT_SYNC1, FRAME, CHECKSUM_LOW, CHECKSUM_HIGH };

static void put_i16(uint8_t *out, int16_t value)
{
    out[0] = (uint8_t)((uint16_t)value & 0xFFU);
    out[1] = (uint8_t)((uint16_t)value >> 8);
}

static int16_t get_i16(const uint8_t *in)
{
    return (int16_t)(uint16_t)(in[0] | (in[1] << 8));
}

size_t track_packet_encode(const track_position_t *position,
                           uint8_t out[TRACK_PKT_POSITION_SIZE])
{
    size_t i = 0;
    out[i++] = TRACK_PKT_SYNC0;
    out[i++] = TRACK_PKT_SYNC1;
    out[i++] = TRACK_PKT_TYPE_POSITION;
    out[i++] = position->seq;
    out[i++] = TRACK_PKT_POSITION_LEN;
    out[i++] = position->flags;
    put_i16(&out[i], position->x_mm); i += 2;
    put_i16(&out[i], position->y_mm); i += 2;
    put_i16(&out[i], position->z_mm); i += 2;
    put_i16(&out[i], position->roll_ddeg); i += 2;
    put_i16(&out[i], position->pitch_ddeg); i += 2;

    uint16_t sum = 0;
    for (size_t j = 2; j < i; j++) { sum += out[j]; }
    out[i++] = (uint8_t)(sum & 0xFFU);
    out[i++] = (uint8_t)(sum >> 8);
    return i;
}

void track_parser_reset(track_parser_t *parser)
{
    parser->state = WAIT_SYNC0;
    parser->count = 0;
    parser->checksum = 0;
}

bool track_parser_feed(track_parser_t *parser, uint8_t byte, track_position_t *position)
{
    switch (parser->state) {
    case WAIT_SYNC0:
        if (byte == TRACK_PKT_SYNC0) { parser->state = WAIT_SYNC1; }
        return false;
    case WAIT_SYNC1:
        if (byte == TRACK_PKT_SYNC1) {
            parser->state = FRAME;
            parser->count = 0;
            parser->checksum = 0;
        } else if (byte != TRACK_PKT_SYNC0) {
            parser->state = WAIT_SYNC0;
        }
        return false;
    case FRAME:
        /* Only position packets are accepted; anything else resynchronizes. */
        if ((parser->count == 0U && byte != TRACK_PKT_TYPE_POSITION) ||
            (parser->count == 2U && byte != TRACK_PKT_POSITION_LEN)) {
            track_parser_reset(parser);
            return false;
        }
        parser->frame[parser->count++] = byte;
        parser->checksum += byte;
        if (parser->count == sizeof(parser->frame)) { parser->state = CHECKSUM_LOW; }
        return false;
    case CHECKSUM_LOW:
        if (byte != (parser->checksum & 0xFFU)) {
            track_parser_reset(parser);
        } else {
            parser->state = CHECKSUM_HIGH;
        }
        return false;
    default: {
        bool valid = byte == (parser->checksum >> 8);
        track_parser_reset(parser);
        if (!valid) { return false; }
        break;
    }
    }

    const uint8_t *payload = &parser->frame[3];
    position->seq = parser->frame[1];
    position->flags = payload[0];
    position->x_mm = get_i16(&payload[1]);
    position->y_mm = get_i16(&payload[3]);
    position->z_mm = get_i16(&payload[5]);
    position->roll_ddeg = get_i16(&payload[7]);
    position->pitch_ddeg = get_i16(&payload[9]);
    return true;
}
