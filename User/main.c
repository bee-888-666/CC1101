#include "stm32f10x.h"
#include "Serial.h"
#include "spi.h"
#include "CC1101.h"
#include "Delay.h"
#include "protocol_math.h"
#include <string.h>

#define BUCKET_COPIES          3U
#define BUCKET_WAIT_MS         1000U
#define RECENT_VALID_COUNT     16U

typedef struct
{
    uint8_t frame[BUCKET_COPIES][RX_PACKET_LEN];
    uint8_t count;
} RxBucket_t;

typedef struct
{
    uint8_t header[PROTOCOL_HEADER_LEN];
    uint8_t decoded[VITERBI_OUTPUT_BYTES];
    uint8_t decodedOk;
    uint8_t crcOk;
} DecodedCopy_t;

typedef struct
{
    uint8_t used;
    uint16_t sequence;
    uint8_t key[VITERBI_OUTPUT_BYTES];
} ValidHistory_t;
/*完成解交织、译码、CRC*/
static void Decode_Copy(
    const uint8_t frame[RX_PACKET_LEN],
    DecodedCopy_t *copy
)
{
    uint8_t codedBits[VITERBI_INPUT_BITS];
    uint8_t result;

    memcpy(copy->header, frame, PROTOCOL_HEADER_LEN);
    Math_Deinterleave(
        &frame[PROTOCOL_HEADER_LEN],
        codedBits
    );

    result = Math_ViterbiDecode(codedBits, copy->decoded);
    copy->decodedOk = (uint8_t)(result == VITERBI_OK);
    copy->crcOk = 0U;

    if (copy->decodedOk != 0U)
    {
        copy->crcOk = Math_CRCheck(copy->header, copy->decoded);
    }
}
/*多数表决*/
static uint8_t Vote_Byte(
    const uint8_t values[BUCKET_COPIES],
    const uint8_t valid[BUCKET_COPIES],
    uint8_t *voted
)
{
    uint8_t i;
    uint8_t j;
    uint8_t validCount = 0U;

    for (i = 0U; i < BUCKET_COPIES; i++)
    {
        if (valid[i] != 0U)
        {
            validCount++;
        }
    }

    if (validCount == 0U)
    {
        return 0U;
    }

    for (i = 0U; i < BUCKET_COPIES; i++)
    {
        uint8_t frequency = 0U;

        if (valid[i] == 0U)
        {
            continue;
        }

        for (j = 0U; j < BUCKET_COPIES; j++)
        {
            if ((valid[j] != 0U) && (values[j] == values[i]))
            {
                frequency++;
            }
        }

        if ((uint8_t)(2U * frequency) > validCount)
        {
            *voted = values[i];
            return 1U;
        }
    }

    return 0U;
}

static uint8_t Vote_Header(
    const DecodedCopy_t copies[BUCKET_COPIES],
    uint8_t votedHeader[PROTOCOL_HEADER_LEN]
)
{
    uint8_t valid[BUCKET_COPIES] = { 1U, 1U, 1U };
    uint8_t values[BUCKET_COPIES];
    uint8_t byteIndex;
    uint8_t copyIndex;

    for (byteIndex = 0U; byteIndex < PROTOCOL_HEADER_LEN; byteIndex++)
    {
        for (copyIndex = 0U; copyIndex < BUCKET_COPIES; copyIndex++)
        {
            values[copyIndex] = copies[copyIndex].header[byteIndex];
        }

        if (Vote_Byte(values, valid, &votedHeader[byteIndex]) == 0U)
        {
            return 0U;
        }
    }

    return Packet_Parse(votedHeader, PROTOCOL_HEADER_LEN);
}

static uint8_t Vote_Decoded(
    const DecodedCopy_t copies[BUCKET_COPIES],
    uint8_t votedDecoded[VITERBI_OUTPUT_BYTES]
)
{
    uint8_t valid[BUCKET_COPIES];
    uint8_t values[BUCKET_COPIES];
    uint8_t byteIndex;
    uint8_t copyIndex;
    uint8_t validCount = 0U;

    for (copyIndex = 0U; copyIndex < BUCKET_COPIES; copyIndex++)
    {
        valid[copyIndex] = copies[copyIndex].decodedOk;
        if (valid[copyIndex] != 0U)
        {
            validCount++;
        }
    }

    if (validCount < 2U)
    {
        return 0U;
    }

    for (byteIndex = 0U; byteIndex < VITERBI_OUTPUT_BYTES; byteIndex++)
    {
        for (copyIndex = 0U; copyIndex < BUCKET_COPIES; copyIndex++)
        {
            values[copyIndex] = copies[copyIndex].decoded[byteIndex];
        }

        if (Vote_Byte(
                values,
                valid,
                &votedDecoded[byteIndex]
            ) == 0U)
        {
            return 0U;
        }
    }

    return 1U;
}

static uint8_t Process_Bucket(
    const RxBucket_t *bucket,
    uint8_t resultHeader[PROTOCOL_HEADER_LEN],
    uint8_t resultDecoded[VITERBI_OUTPUT_BYTES]
)
{
    DecodedCopy_t copies[BUCKET_COPIES];
    uint8_t votedHeader[PROTOCOL_HEADER_LEN];
    uint8_t votedDecoded[VITERBI_OUTPUT_BYTES];
    uint8_t copyIndex;

    for (copyIndex = 0U; copyIndex < BUCKET_COPIES; copyIndex++)
    {
        Decode_Copy(bucket->frame[copyIndex], &copies[copyIndex]);
    }

    /* A complete CRC-valid copy is the strongest result. */
    for (copyIndex = 0U; copyIndex < BUCKET_COPIES; copyIndex++)
    {
        if ((copies[copyIndex].crcOk != 0U) &&
            (Packet_Parse(
                copies[copyIndex].header,
                PROTOCOL_HEADER_LEN
            ) != 0U))
        {
            memcpy(resultHeader, copies[copyIndex].header,
                   PROTOCOL_HEADER_LEN);
            memcpy(resultDecoded, copies[copyIndex].decoded,
                   VITERBI_OUTPUT_BYTES);
            return 1U;
        }
    }

    /*
     * All copies failed CRC. Vote the header, then check every successfully
     * decoded payload against the voted header.
     */
    if (Vote_Header(copies, votedHeader) == 0U)
    {
        return 0U;
    }

    for (copyIndex = 0U; copyIndex < BUCKET_COPIES; copyIndex++)
    {
        if ((copies[copyIndex].decodedOk != 0U) &&
            (Math_CRCheck(
                votedHeader,
                copies[copyIndex].decoded
            ) != 0U))
        {
            memcpy(resultHeader, votedHeader, PROTOCOL_HEADER_LEN);
            memcpy(resultDecoded, copies[copyIndex].decoded,
                   VITERBI_OUTPUT_BYTES);
            return 1U;
        }
    }

    /*
     * Also vote payload + received CRC. This recovers one damaged copy when
     * the other two decoded copies agree.
     */
    if ((Vote_Decoded(copies, votedDecoded) != 0U) &&
        (Math_CRCheck(votedHeader, votedDecoded) != 0U))
    {
        memcpy(resultHeader, votedHeader, PROTOCOL_HEADER_LEN);
        memcpy(resultDecoded, votedDecoded, VITERBI_OUTPUT_BYTES);
        return 1U;
    }

    return 0U;
}

static uint8_t History_Contains(
    const ValidHistory_t history[RECENT_VALID_COUNT],
    uint16_t sequence,
    const uint8_t key[VITERBI_OUTPUT_BYTES]
)
{
    uint8_t i;

    for (i = 0U; i < RECENT_VALID_COUNT; i++)
    {
        if ((history[i].used != 0U) &&
            (history[i].sequence == sequence) &&
            (memcmp(history[i].key, key, VITERBI_OUTPUT_BYTES) == 0))
        {
            return 1U;
        }
    }

    return 0U;
}

static void History_Add(
    ValidHistory_t history[RECENT_VALID_COUNT],
    uint8_t *position,
    uint16_t sequence,
    const uint8_t key[VITERBI_OUTPUT_BYTES]
)
{
    history[*position].used = 1U;
    history[*position].sequence = sequence;
    memcpy(
        history[*position].key,
        key,
        VITERBI_OUTPUT_BYTES
    );

    *position = (uint8_t)(
        (*position + 1U) % RECENT_VALID_COUNT
    );
}

int main(void)
{
    uint8_t initResult;
    uint8_t marcState;
    uint8_t result;
    uint8_t bucketResult;
    uint8_t resultHeader[PROTOCOL_HEADER_LEN];
    uint8_t resultDecoded[VITERBI_OUTPUT_BYTES];
    uint8_t historyPosition = 0U;
    uint16_t sequence;
    uint16_t receivedCrc;
    RxBucket_t bucket;
    ValidHistory_t history[RECENT_VALID_COUNT];

    memset(&bucket, 0, sizeof(bucket));
    memset(history, 0, sizeof(history));

    Serial_Init();
    spi_InIt();

    initResult = CC1101_InIt();
    if (initResult != CC1101_INIT_OK)
    {
        Serial_Printf("CC1101 INIT FAIL: %u\r\n", initResult);
        while (1)
        {
        }
    }

    CC1101_Exti();
    CC1101_SetRx();
    Delay_ms(10U);

    marcState = (uint8_t)(
        CC1101_ReadStatus(CC1101_MARCSTATE) & 0x1FU
    );
    Serial_Printf("MARCSTATE=%02X\r\n", marcState);

    if (marcState != 0x0DU)
    {
        Serial_SendString("RX FAIL\r\n");
        while (1)
        {
        }
    }

    Serial_SendString("RX READY\r\n");

    while (1)
    {
        bucket.count = 0U;

        while (bucket.count < BUCKET_COPIES)
        {
            result = CC1101_WaitPacket(BUCKET_WAIT_MS);

            if (result == CC1101_RX_FRAME_READY)
            {
                memcpy(
                    bucket.frame[bucket.count],
                    rx_buf,
                    RX_PACKET_LEN
                );
                bucket.count++;
            }
            else
            {
                if (bucket.count != 0U)
                {
                    Serial_Printf(
                        "BUCKET RESET count=%u\r\n",
                        bucket.count
                    );
                }

                if (result == CC1101_RX_FIFO_OVERFLOW)
                {
                    Serial_SendString("FIFO OVERFLOW\r\n");
                }

                bucket.count = 0U;
            }
        }

        bucketResult = Process_Bucket(
            &bucket,
            resultHeader,
            resultDecoded
        );

        if (bucketResult == 0U)
        {
            Serial_SendString("BUCKET DROP\r\n");
            continue;
        }

        sequence = (uint16_t)(
            ((uint16_t)resultHeader[1] << 8U) |
            resultHeader[2]
        );

        if (History_Contains(
                history,
                sequence,
                resultDecoded
            ) == 0U)
        {
            receivedCrc = (uint16_t)(
                ((uint16_t)resultDecoded[4] << 8U) |
                resultDecoded[5]
            );

            Serial_Printf(
                "seq=%04X payload=%02X %02X %02X %02X crc=%04X\r\n",
                (unsigned int)sequence,
                (unsigned int)resultDecoded[0],
                (unsigned int)resultDecoded[1],
                (unsigned int)resultDecoded[2],
                (unsigned int)resultDecoded[3],
                (unsigned int)receivedCrc
            );

            History_Add(
                history,
                &historyPosition,
                sequence,
                resultDecoded
            );
        }
    }
}
