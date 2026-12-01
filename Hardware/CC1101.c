#include "stm32f10x.h"
#include "CC1101.h"
#include "spi.h"
#include "Serial.h"
#include "Delay.h"

#define CC1101_WRITE_SINGLE  0x00U
#define CC1101_WRITE_BURST   0x40U
#define CC1101_READ_SINGLE   0x80U
#define CC1101_READ_BURST    0xC0U

typedef struct
{
    uint8_t address;
    uint8_t value;
} CC1101_ConfigEntry;

static const CC1101_ConfigEntry gConfig[] =
{
    { CC1101_IOCFG2,    0x2EU },
    { CC1101_IOCFG1,    0x2EU },
    { CC1101_IOCFG0,    0x01U },
    { CC1101_FIFOTHR,   0x47U },
    { CC1101_SYNC1,     0x87U },
    { CC1101_SYNC0,     0x99U },
    { CC1101_PKTLEN,    RX_PACKET_LEN },
    { CC1101_PKTCTRL1,  0x00U },
    { CC1101_PKTCTRL0,  0x00U },
    { CC1101_ADDR,      0x00U },
    { CC1101_CHANNR,    0x00U },
    { CC1101_FSCTRL1,   0x06U },
    { CC1101_FSCTRL0,   0x00U },
    { CC1101_FREQ2,     0x10U },
    { CC1101_FREQ1,     0xA9U },
    { CC1101_FREQ0,     0x5BU },
    { CC1101_MDMCFG4,   0xF5U },
    { CC1101_MDMCFG3,   0x83U },
    { CC1101_MDMCFG2,   0x12U },
    { CC1101_MDMCFG1,   0x22U },
    { CC1101_MDMCFG0,   0xF8U },
    { CC1101_DEVIATN,   0x15U },
    { CC1101_MCSM2,     0x07U },
    { CC1101_MCSM1,     0x0CU },
    { CC1101_MCSM0,     0x18U },
    { CC1101_FOCCFG,    0x16U },
    { CC1101_BSCFG,     0x6CU },
    { CC1101_AGCCTRL2,  0x03U },
    { CC1101_AGCCTRL1,  0x40U },
    { CC1101_AGCCTRL0,  0x91U },
    { CC1101_FREND1,    0x56U },
    { CC1101_FREND0,    0x10U },
    { CC1101_FSCAL3,    0xE9U },
    { CC1101_FSCAL2,    0x2AU },
    { CC1101_FSCAL1,    0x00U },
    { CC1101_FSCAL0,    0x1FU },
    {CC1101_WOREVT1,0x87},
    {CC1101_WOREVT0,     0x6B},
    {CC1101_WORCTRL,     0xFB  },
    {CC1101_RCCTRL1,    0x41   },
    {CC1101_RCCTRL0,     0x00      },
    {CC1101_FSTEST,       0x59       },
    {CC1101_PTEST,        0x7F    },
    {CC1101_AGCTEST,     0x3F     },
    
    {CC1101_TEST2,        0x88    },
    {CC1101_TEST1,       0x31     },
    {CC1101_TEST0,       0x0B     },
};

uint8_t rx_buf[RX_PACKET_LEN];
volatile uint8_t rx_flag = 0U;
volatile uint8_t rx_error = 0U;

#define RX_QUEUE_SLOTS (CC1101_FRAME_QUEUE_DEPTH + 1U)

static uint8_t gRxQueue[RX_QUEUE_SLOTS][RX_PACKET_LEN];
static volatile uint8_t gRxQueueHead = 0U;
static volatile uint8_t gRxQueueTail = 0U;
static volatile uint32_t gRxDroppedCount = 0U;
static uint8_t gFifoPollTicks = 0U;
static uint8_t gRecoveryTicks = 0U;
static uint8_t gPartialRxChecks = 0U;

static void CC1101_ResetWaitCounters(void)
{
    gFifoPollTicks = 0U;
    gRecoveryTicks = 0U;
    gPartialRxChecks = 0U;
}

uint32_t CC1101_GetDroppedFrameCount(void)
{
    return gRxDroppedCount;
}

uint8_t Board_CC1101_MisoRead(void)
{
    return (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_6) == Bit_SET) ? 1U : 0U;
}

static uint8_t CC1101_WaitReady(void)
{
    volatile uint32_t timeout = 200000U;

    while ((Board_CC1101_MisoRead() != 0U) && (timeout > 0U))
    {
        --timeout;
    }

    return (timeout > 0U) ? 1U : 0U;
}

void CC1101_WriteReg(uint8_t addr, uint8_t data)
{
    CC1101_CS(0);
    (void)CC1101_WaitReady();
    (void)Spi_SwapByte((uint8_t)(addr | CC1101_WRITE_SINGLE));
    (void)Spi_SwapByte(data);
    CC1101_CS(1);
}

uint8_t CC1101_ReadReg(uint8_t addr)
{
    uint8_t value;

    CC1101_CS(0);
    (void)CC1101_WaitReady();
    (void)Spi_SwapByte((uint8_t)(addr | CC1101_READ_SINGLE));
    value = Spi_SwapByte(0x00U);
    CC1101_CS(1);

    return value;
}

uint8_t CC1101_ReadStatus(uint8_t addr)
{
    uint8_t value;

    CC1101_CS(0);
    (void)CC1101_WaitReady();
    (void)Spi_SwapByte((uint8_t)(addr | CC1101_READ_BURST));
    value = Spi_SwapByte(0x00U);
    CC1101_CS(1);

    return value;
}

void CC1101_Strobe(uint8_t command)
{
    CC1101_CS(0);
    (void)CC1101_WaitReady();
    (void)Spi_SwapByte(command);
    if (command == CC1101_SRES)
    {
        (void)CC1101_WaitReady();
    }
    CC1101_CS(1);
}

void CC1101_WriteBurst(
    uint8_t address,
    const uint8_t *data,
    uint8_t length
)
{
    uint8_t index;

    if (data == 0)
    {
        return;
    }

    CC1101_CS(0);
    (void)CC1101_WaitReady();
    (void)Spi_SwapByte((uint8_t)(address | CC1101_WRITE_BURST));
    for (index = 0U; index < length; index++)
    {
        (void)Spi_SwapByte(data[index]);
    }
    CC1101_CS(1);
}

void CC1101_ReadBurst(
    uint8_t address,
    uint8_t *data,
    uint8_t length
)
{
    uint8_t index;

    if (data == 0)
    {
        return;
    }

    CC1101_CS(0);
    (void)CC1101_WaitReady();
    (void)Spi_SwapByte((uint8_t)(address | CC1101_READ_BURST));
    for (index = 0U; index < length; index++)
    {
        data[index] = Spi_SwapByte(0x00U);
    }
    CC1101_CS(1);
}

void CC1101_ReadFIFO(
    uint8_t address,
    uint8_t *buffer,
    uint8_t length
)
{
    CC1101_ReadBurst(address, buffer, length);
}

uint8_t CC1101_WriteReg_Check(uint8_t addr, uint8_t value)
{
    uint8_t index;
    uint8_t readback = 0U;

    for (index = 0U; index < 10U; index++)
    {
        CC1101_WriteReg(addr, value);
        Delay_us(3U);
        readback = CC1101_ReadReg(addr);
        if (readback == value)
        {
            return 0U;
        }
    }

    Serial_Printf(
        "Reg %02X expected %02X got %02X\r\n",
        addr,
        value,
        readback
    );
    return 1U;
}

void CC1101_Exti(void)
{
    GPIO_InitTypeDef gpio;
    EXTI_InitTypeDef exti;
    NVIC_InitTypeDef nvic;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource0);
    EXTI_ClearITPendingBit(EXTI_Line0);

    exti.EXTI_Line = EXTI_Line0;
    exti.EXTI_LineCmd = ENABLE;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_Init(&exti);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nvic.NVIC_IRQChannel = EXTI0_IRQn;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    nvic.NVIC_IRQChannelPreemptionPriority = 0U;
    nvic.NVIC_IRQChannelSubPriority = 0U;
    NVIC_Init(&nvic);
}

void CC1101_NoExti(void)
{
    EXTI_InitTypeDef exti;

    NVIC_DisableIRQ(EXTI0_IRQn);
    EXTI_ClearITPendingBit(EXTI_Line0);

    exti.EXTI_Line = EXTI_Line0;
    exti.EXTI_LineCmd = DISABLE;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_Init(&exti);
}

uint8_t CC1101_InIt(void)
{
    uint8_t index;
    uint8_t status;

    CC1101_CS(1);
    Delay_ms(1U);

    CC1101_Strobe(CC1101_SRES);
    Delay_ms(5U);

    CC1101_Strobe(CC1101_SIDLE);
    Delay_ms(1U);

    for (index = 0U;
         index < (uint8_t)(sizeof(gConfig) / sizeof(gConfig[0]));
         index++)
    {
        status = CC1101_WriteReg_Check(
            gConfig[index].address,
            gConfig[index].value
        );
        if (status != 0U)
        {
            return CC1101_INIT_READBACK_ERROR;
        }
    }

    return CC1101_INIT_OK;
}

void CC1101_SetRx(void)
{
    CC1101_Strobe(CC1101_SIDLE);
    Delay_ms(1U);

    CC1101_Strobe(0x3AU);
    Delay_ms(1U);

    CC1101_Strobe(CC1101_SCAL);
    Delay_ms(2U);

    CC1101_Strobe(CC1101_SRX);
    Delay_ms(2U);
}

static void CC1101_RestartRx(void)
{
    CC1101_Strobe(CC1101_SIDLE);
    Delay_ms(1U);
    CC1101_Strobe(0x3AU);
    Delay_ms(1U);
    CC1101_Strobe(CC1101_SCAL);
    Delay_ms(2U);
    CC1101_Strobe(CC1101_SRX);
    Delay_ms(2U);
}

static void CC1101_QueueRxFrame(const uint8_t *frame)
{
    uint8_t nextHead = (uint8_t)(
        (gRxQueueHead + 1U) % RX_QUEUE_SLOTS
    );
    uint8_t i;

    if (nextHead == gRxQueueTail)
    {
        ++gRxDroppedCount;
        return;
    }

    for (i = 0U; i < RX_PACKET_LEN; i++)
    {
        gRxQueue[gRxQueueHead][i] = frame[i];
    }

    gRxQueueHead = nextHead;
    rx_flag = 1U;
}

static uint8_t CC1101_PopRxFrame(uint8_t *frame)
{
    uint32_t primask;
    uint8_t i;
    uint8_t result = 0U;

    primask = __get_PRIMASK();
    __disable_irq();

    if (gRxQueueHead != gRxQueueTail)
    {
        for (i = 0U; i < RX_PACKET_LEN; i++)
        {
            frame[i] = gRxQueue[gRxQueueTail][i];
        }

        gRxQueueTail = (uint8_t)(
            (gRxQueueTail + 1U) % RX_QUEUE_SLOTS
        );

        if (gRxQueueHead == gRxQueueTail)
        {
            rx_flag = 0U;
        }

        result = 1U;
    }

    if ((primask & 1U) == 0U)
    {
        __enable_irq();
    }

    return result;
}

void EXTI0_IRQHandler(void)
{
    uint8_t localFrame[RX_PACKET_LEN];
    uint8_t rxBytes;

    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line0);

        while (1)
        {
            rxBytes = CC1101_ReadStatus(CC1101_RXBYTES);

            if ((rxBytes & 0x80U) != 0U)
            {
                CC1101_RestartRx();
                rx_error = CC1101_RX_FIFO_OVERFLOW;
                return;
            }

            rxBytes &= 0x7FU;
            if (rxBytes < RX_PACKET_LEN)
            {
                return;
            }

            CC1101_ReadBurst(
                CC1101_RX_FIFO,
                localFrame,
                RX_PACKET_LEN
            );
            CC1101_QueueRxFrame(localFrame);
        }
    }
}

uint8_t CC1101_WaitPacket(uint32_t timeout_ms)
{
    while (timeout_ms > 0U)
    {
        if (CC1101_PopRxFrame(rx_buf) != 0U)
        {
            CC1101_ResetWaitCounters();
            return CC1101_RX_FRAME_READY;
        }

        /*
         * Fallback for a missed GDO0 edge: if a complete packet is already
         * present in RX FIFO, read it without waiting for another interrupt.
         */
        ++gFifoPollTicks;
        if (gFifoPollTicks >= 10U)
        {
            uint32_t primask;
            uint8_t rxBytes;

            gFifoPollTicks = 0U;
            primask = __get_PRIMASK();
            __disable_irq();

            rxBytes = CC1101_ReadStatus(CC1101_RXBYTES);

            if ((rxBytes & 0x80U) != 0U)
            {
                CC1101_RestartRx();
                rx_error = CC1101_RX_FIFO_OVERFLOW;
            }
            else if ((rxBytes & 0x7FU) >= RX_PACKET_LEN)
            {
                CC1101_ReadBurst(
                    CC1101_RX_FIFO,
                    rx_buf,
                    RX_PACKET_LEN
                );

                if ((primask & 1U) == 0U)
                {
                    __enable_irq();
                }
                CC1101_ResetWaitCounters();
                return CC1101_RX_FRAME_READY;
            }

            if ((primask & 1U) == 0U)
            {
                __enable_irq();
            }
        }

        if (rx_error != 0U)
        {
            uint8_t error = rx_error;
            rx_error = 0U;
            CC1101_ResetWaitCounters();
            return error;
        }

        /*
         * Recover once per 100 ms if RX stopped, FIFO overflowed, GDO0 is
         * stuck high with an empty FIFO, or a partial packet remains too
         * long. A normal 19-byte packet takes about 127 ms at 1.2 kbps.
         */
        ++gRecoveryTicks;
        if (gRecoveryTicks >= 100U)
        {
            uint8_t marcState;
            uint8_t rxBytes;
            uint8_t rxCount;
            uint8_t recover = 0U;
            uint32_t primask;

            gRecoveryTicks = 0U;

            primask = __get_PRIMASK();
            __disable_irq();
            marcState = (uint8_t)(
                CC1101_ReadStatus(CC1101_MARCSTATE) & 0x1FU
            );
            rxBytes = CC1101_ReadStatus(CC1101_RXBYTES);
            rxCount = (uint8_t)(rxBytes & 0x7FU);

            if ((marcState != 0x0DU) ||
                ((rxBytes & 0x80U) != 0U) ||
                ((GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_0) == Bit_SET) &&
                 (rxCount == 0U)))
            {
                recover = 1U;
            }
            else if ((rxCount > 0U) && (rxCount < RX_PACKET_LEN))
            {
                ++gPartialRxChecks;
                if (gPartialRxChecks >= 3U)
                {
                    recover = 1U;
                }
            }
            else
            {
                gPartialRxChecks = 0U;
            }

            if (recover != 0U)
            {
                CC1101_RestartRx();
                gPartialRxChecks = 0U;
            }

            if ((primask & 1U) == 0U)
            {
                __enable_irq();
            }
        }

        Delay_ms(1U);
        timeout_ms--;
    }

    if (CC1101_PopRxFrame(rx_buf) != 0U)
    {
        CC1101_ResetWaitCounters();
        return CC1101_RX_FRAME_READY;
    }

    return CC1101_RX_NO_FRAME;
}
uint8_t Packet_Parse(const uint8_t *buffer, uint8_t length)
{
    if ((buffer == 0) || (length < 5U))
    {
        return 0U;
    }

    /* Bytes 1 and 2 are one 16-bit sequence number, not source/destination IDs. */
    if (buffer[0] != 0x02U)
    {
        return 0U;
    }
    if (buffer[3] != 0x04U)
    {
        return 0U;
    }
    if (buffer[4] != 0x03U)
    {
        return 0U;
    }

    return 1U;
}
