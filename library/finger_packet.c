#include "finger_packet.h"

enum { WAIT_SYNC0, WAIT_SYNC1, FRAME, CHECKSUM_LOW, CHECKSUM_HIGH };

size_t finger_packet_encode(const finger_packet_t *packet, uint8_t out[FINGER_PKT_SIZE])
{
    size_t i = 0;
    out[i++] = FINGER_PKT_SYNC0;
    out[i++] = FINGER_PKT_SYNC1;
    out[i++] = FINGER_PKT_TYPE;
    out[i++] = packet->seq;
    out[i++] = FINGER_PKT_LEN;
    out[i++] = (uint8_t)(packet->valid & FINGER_ALL_VALID);
    for (unsigned f = 0; f < FINGER_PKT_FINGERS; f++) {
        uint16_t closure = packet->closure[f] > FINGER_CLOSED ? FINGER_CLOSED : packet->closure[f];
        out[i++] = (uint8_t)(closure & 0xFFU);
        out[i++] = (uint8_t)(closure >> 8);
    }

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
            (parser->count == 2U && byte != FINGER_PKT_LEN)) {
            finger_parser_reset(parser);
            return false;
        }
        parser->frame[parser->count++] = byte;
        parser->checksum += byte;
        if (parser->count == sizeof(parser->frame)) { parser->state = CHECKSUM_LOW; }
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
    *packet = result;
    return true;
}
