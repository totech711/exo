#include "finger_packet.h"

enum { WAIT_SYNC0, WAIT_SYNC1, FRAME, CHECKSUM_LOW, CHECKSUM_HIGH };

#define VALID_BITS (FINGER_ALL_VALID | FINGER_PKT_ROLL | FINGER_PKT_PITCH)

static int16_t clamp(int16_t value, int16_t limit)
{
    return value > limit ? limit : value < -limit ? (int16_t)-limit : value;
}

static void put16(uint8_t *out, size_t *i, uint16_t value)
{
    out[(*i)++] = (uint8_t)(value & 0xFFU);
    out[(*i)++] = (uint8_t)(value >> 8);
}

size_t finger_packet_encode(const finger_packet_t *packet, uint8_t out[FINGER_PKT_SIZE])
{
    size_t i = 0;
    out[i++] = FINGER_PKT_SYNC0;
    out[i++] = FINGER_PKT_SYNC1;
    out[i++] = FINGER_PKT_TYPE;
    out[i++] = packet->seq;
    out[i++] = FINGER_PKT_LEN;
    out[i++] = (uint8_t)(packet->valid & VALID_BITS);
    for (unsigned f = 0; f < FINGER_PKT_FINGERS; f++) {
        put16(out, &i, packet->closure[f] > FINGER_CLOSED ? FINGER_CLOSED : packet->closure[f]);
    }
    put16(out, &i, (uint16_t)clamp(packet->roll_ddeg, FINGER_PKT_ROLL_MAX));
    put16(out, &i, (uint16_t)clamp(packet->pitch_ddeg, FINGER_PKT_PITCH_MAX));

    uint16_t sum = 0;
    for (size_t j = 2; j < i; j++) { sum += out[j]; }
    out[i++] = (uint8_t)(sum & 0xFFU);
    out[i++] = (uint8_t)(sum >> 8);
    return i;
}

void finger_parser_reset(finger_parser_t *parser)
{
    parser->state = WAIT_SYNC0;
    parser->count = 0;
    parser->length = 0;
    parser->checksum = 0;
}

bool finger_parser_feed(finger_parser_t *parser, uint8_t byte, finger_packet_t *packet)
{
    switch (parser->state) {
    case WAIT_SYNC0:
        if (byte == FINGER_PKT_SYNC0) { parser->state = WAIT_SYNC1; }
        return false;
    case WAIT_SYNC1:
        if (byte == FINGER_PKT_SYNC1) {
            parser->state = FRAME;
            parser->count = 0;
            parser->checksum = 0;
        } else if (byte != FINGER_PKT_SYNC0) {
            parser->state = WAIT_SYNC0;
        }
        return false;
    case FRAME:
        /* Only finger packets are accepted; anything else resynchronizes. */
        if ((parser->count == 0U && byte != FINGER_PKT_TYPE) ||
            (parser->count == 2U && byte != FINGER_PKT_LEN && byte != FINGER_PKT_LEN_OLD)) {
            finger_parser_reset(parser);
            return false;
        }
        if (parser->count == 2U) { parser->length = byte; }
        parser->frame[parser->count++] = byte;
        parser->checksum += byte;
        if (parser->count > 2U && parser->count == 3U + parser->length) { parser->state = CHECKSUM_LOW; }
        return false;
    case CHECKSUM_LOW:
        if (byte != (parser->checksum & 0xFFU)) {
            finger_parser_reset(parser);
        } else {
            parser->state = CHECKSUM_HIGH;
        }
        return false;
    default: {
        bool valid = byte == (parser->checksum >> 8);
        finger_parser_reset(parser);
        if (!valid) { return false; }
        break;
    }
    }

    const uint8_t *payload = &parser->frame[3];
    finger_packet_t result;
    result.seq = parser->frame[1];
    result.valid = (uint8_t)(payload[0] & FINGER_ALL_VALID);
    for (unsigned f = 0; f < FINGER_PKT_FINGERS; f++) {
        result.closure[f] = (uint16_t)(payload[1U + 2U * f] | (payload[2U + 2U * f] << 8));
        if (result.closure[f] > FINGER_CLOSED) { return false; }
    }
    result.roll_ddeg = result.pitch_ddeg = 0;
    if (parser->frame[2] == FINGER_PKT_LEN) {     /* the len byte (reset above cleared length) */
        const uint8_t *angles = &payload[FINGER_PKT_LEN_OLD];
        const int16_t roll = (int16_t)(uint16_t)(angles[0] | (angles[1] << 8));
        const int16_t pitch = (int16_t)(uint16_t)(angles[2] | (angles[3] << 8));
        if (roll > FINGER_PKT_ROLL_MAX || roll < -FINGER_PKT_ROLL_MAX ||
            pitch > FINGER_PKT_PITCH_MAX || pitch < -FINGER_PKT_PITCH_MAX) { return false; }
        result.valid = (uint8_t)(payload[0] & VALID_BITS);
        if (result.valid & FINGER_PKT_ROLL) { result.roll_ddeg = roll; }
        if (result.valid & FINGER_PKT_PITCH) { result.pitch_ddeg = pitch; }
    }
    *packet = result;
    return true;
}
