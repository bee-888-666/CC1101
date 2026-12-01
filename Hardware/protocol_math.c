#include "stm32f10x.h"
#include "protocol_math.h"
#include "stdint.h"

static uint8_t Viterbi_Parity8(uint8_t value)
{
    value ^= (uint8_t)(value >> 4U);
    value &= 0x0FU;
    return (uint8_t)((0x6996U >> value) & 0x01U);
}

static uint8_t Viterbi_HammingDistance2(
    uint8_t expected,
    uint8_t received
)
{
    uint8_t value = (uint8_t)((expected ^ received) & 0x03U);

    value = (uint8_t)((value & 0x01U) + ((value >> 1U) & 0x01U));
    return value;
}


void Math_Deinterleave(
    const uint8_t final_pac[CODE_BYTES],
    uint8_t coded_bits[INTERLEAVE_BITS]
)
{
    uint8_t matrix[INTERLEAVE_ROWS][INTERLEAVE_COLS];
    uint16_t inputIndex = 0U;
    uint16_t outputIndex = 0U;
    uint8_t row;
    uint8_t col;

    if ((final_pac == 0) || (coded_bits == 0))
    {
        return;
    }

    /*
     * The transmitter writes rows and reads columns. Reception therefore
     * writes columns and reads rows to recover the original coded stream.
     */
    for (col = 0U; col < INTERLEAVE_COLS; col++)
    {
        for (row = 0U; row < INTERLEAVE_ROWS; row++)
        {
            matrix[row][col] = (uint8_t)(
                (final_pac[inputIndex / 8U] >>
                 (7U - (inputIndex % 8U))) & 0x01U
            );
            inputIndex++;
        }
    }

    for (row = 0U; row < INTERLEAVE_ROWS; row++)
    {
        for (col = 0U; col < INTERLEAVE_COLS; col++)
        {
            coded_bits[outputIndex++] = matrix[row][col];
        }
    }
}

uint8_t Math_ViterbiDecode(
    const uint8_t coded_bits[VITERBI_INPUT_BITS],
    uint8_t decoded[VITERBI_OUTPUT_BYTES]
)
{
    static int16_t metric[VITERBI_STATES];
    static int16_t nextMetric[VITERBI_STATES];
    static uint8_t previousState[VITERBI_STEPS][VITERBI_STATES];
    static uint8_t inputUsed[VITERBI_STEPS][VITERBI_STATES];
    static uint8_t decodedBits[VITERBI_STEPS];

    const int16_t infinity = 30000;
    uint16_t step;
    uint16_t state;
    int32_t backStep;

    if ((coded_bits == 0) || (decoded == 0))
    {
        return VITERBI_ARG_ERROR;
    }

    for (state = 0U; state < VITERBI_STATES; state++)
    {
        metric[state] = infinity;
    }
    metric[0] = 0;

    for (step = 0U; step < VITERBI_STEPS; step++)
    {
        for (state = 0U; state < VITERBI_STATES; state++)
        {
            nextMetric[state] = infinity;
        }

        for (state = 0U; state < VITERBI_STATES; state++)
        {
            uint8_t inputBit;

            for (inputBit = 0U; inputBit < 2U; inputBit++)
            {
                /* encState: 7-bit value (state<<1 | input) used for output calc */
                uint8_t encState = (uint8_t)(
                    ((state << 1U) | inputBit) & 0x7FU
                );
                /* nextState: only the low 6 bits index the 64-state arrays */
                uint8_t nextState = (uint8_t)(encState & 0x3FU);
                uint8_t c1 = Viterbi_Parity8(
                    (uint8_t)(encState & VITERBI_POLY_1)
                );
                uint8_t c2 = Viterbi_Parity8(
                    (uint8_t)(encState & VITERBI_POLY_2)
                );
                uint8_t expectedPair = (uint8_t)((c1 << 1U) | c2);
                uint8_t receivedPair = (uint8_t)(
                    (coded_bits[2U * step] << 1U) |
                    coded_bits[2U * step + 1U]
                );
                int16_t candidate = (int16_t)(
                    metric[state] +
                    Viterbi_HammingDistance2(expectedPair, receivedPair)
                );

                if (candidate < nextMetric[nextState])
                {
                    nextMetric[nextState] = candidate;
                    previousState[step][nextState] = (uint8_t)state;
                    inputUsed[step][nextState] = inputBit;
                }
            }
        }

        for (state = 0U; state < VITERBI_STATES; state++)
        {
            metric[state] = nextMetric[state];
        }
    }

    state = 0U;
    if (metric[state] >= infinity)
    {
        return VITERBI_PATH_ERROR;
    }

    /* 回溯 */
    for (backStep = (int32_t)VITERBI_STEPS - 1; backStep >= 0; backStep--)
    {
        decodedBits[backStep] = inputUsed[backStep][state];
        state = previousState[backStep][state];
    }

    /* 检查 6 个尾零 */
    for (step = VITERBI_DATA_BITS; step < VITERBI_STEPS; step++)
    {
        if (decodedBits[step] != 0U)
        {
            return VITERBI_TAIL_ERROR;
        }
    }

    for (step = 0U; step < VITERBI_OUTPUT_BYTES; step++)
    {
        decoded[step] = 0U;
    }

    for (step = 0U; step < VITERBI_DATA_BITS; step++)
    {
        decoded[step / 8U] |= (uint8_t)(
            decodedBits[step] << (7U - (step % 8U))
        );
    }

    return VITERBI_OK;
}

uint16_t Math_CRC( const uint8_t *data,uint16_t length)
{
    uint16_t crc = 0x0000U;
    uint16_t i;
    uint8_t bit;
    if((data==0)&&(length !=0))
    {
        return 0;
    }
    for(i=0;i<length ;i++)
    {
        crc^=(uint16_t )((uint16_t)data[i] << 8U);//
        for(bit=0;bit<8U;bit++)
        {//第一位如果是1，就左移，再异或
            if((crc & 0x8000U)!=0U){
                crc=(uint16_t )(
                ((uint16_t)( crc<<1U )^PROTOCOL_CRC_POLY)
                );
            }
            else {
                crc=(crc<<1U);
            }
                
        }
    }
    return crc;
}
uint8_t Math_CRCheck(const uint8_t header[PROTOCOL_HEADER_LEN],const uint8_t decoded[VITERBI_TAIL_BITS])
{
    uint8_t crcInput[PROTOCOL_HEADER_LEN+PROTOCOL_PAYLOAD_LEN];
    uint16_t crcReceived;
    uint16_t crcCalculated;

    if ((header == 0) || (decoded == 0))
    {
        return 0U;
    }

    /* CRC覆盖范围：头部5字节 + 载荷4字节 */
    crcInput[0] = header[0];
    crcInput[1] = header[1];
    crcInput[2] = header[2];
    crcInput[3] = header[3];
    crcInput[4] = header[4];

    crcInput[5] = decoded[0];
    crcInput[6] = decoded[1];
    crcInput[7] = decoded[2];
    crcInput[8] = decoded[3];

    /* 线上CRC使用大端字节序 */
    crcReceived = (uint16_t)(
        ((uint16_t)decoded[4] << 8U) |
        decoded[5]
    );

    crcCalculated = Math_CRC(crcInput, 9U);

    return (uint8_t)(crcReceived == crcCalculated);//返回0或1
    
}
