#ifndef __MATH_H
#define __MATH_H


#define CODE_BYTES           14U
#define INTERLEAVE_ROWS      8U
#define INTERLEAVE_COLS      14U
#define INTERLEAVE_BITS      (INTERLEAVE_ROWS * INTERLEAVE_COLS)

#define VITERBI_K            7U
#define VITERBI_STATES       64U
#define VITERBI_DATA_BITS    48U
#define VITERBI_TAIL_BITS    6U
#define VITERBI_STEPS        54U
#define VITERBI_CODED_BITS   108U
#define VITERBI_INPUT_BITS   112U
#define VITERBI_OUTPUT_BYTES 6U

#define VITERBI_POLY_1       0x79U
#define VITERBI_POLY_2       0x5BU

#define VITERBI_OK           0U
#define VITERBI_ARG_ERROR    1U
#define VITERBI_PATH_ERROR   2U
#define VITERBI_TAIL_ERROR   3U

#define PROTOCOL_HEADER_LEN  5U
#define PROTOCOL_PAYLOAD_LEN 4U
#define PROTOCOL_CRC_POLY    0x0589U

void Math_Deinterleave(
    const uint8_t final_pac[CODE_BYTES],
    uint8_t coded_bits[INTERLEAVE_BITS]
);

uint8_t Math_ViterbiDecode(
    const uint8_t coded_bits[VITERBI_INPUT_BITS],
    uint8_t decoded[VITERBI_OUTPUT_BYTES]
);
uint16_t Math_CRC( const uint8_t *data,uint16_t length);
uint8_t Math_CRCheck(const uint8_t header[PROTOCOL_HEADER_LEN],const uint8_t decoded[VITERBI_TAIL_BITS]);
#endif
