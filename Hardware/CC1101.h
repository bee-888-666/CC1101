#ifndef __CC1101_H
#define __CC1101_H

#include "stm32f10x.h"
/* Configuration register addresses, writable/readable through SPI. */
#define CC1101_IOCFG2       0x00U
#define CC1101_IOCFG1       0x01U
#define CC1101_IOCFG0       0x02U
#define CC1101_FIFOTHR      0x03U
#define CC1101_SYNC1        0x04U
#define CC1101_SYNC0        0x05U
#define CC1101_PKTLEN       0x06U
#define CC1101_PKTCTRL1     0x07U
#define CC1101_PKTCTRL0     0x08U
#define CC1101_ADDR         0x09U
#define CC1101_CHANNR       0x0AU
#define CC1101_FSCTRL1      0x0BU
#define CC1101_FSCTRL0      0x0CU
#define CC1101_FREQ2        0x0DU
#define CC1101_FREQ1        0x0EU
#define CC1101_FREQ0        0x0FU
#define CC1101_MDMCFG4      0x10U
#define CC1101_MDMCFG3      0x11U
#define CC1101_MDMCFG2      0x12U
#define CC1101_MDMCFG1      0x13U
#define CC1101_MDMCFG0      0x14U
#define CC1101_DEVIATN      0x15U
#define CC1101_MCSM2        0x16U
#define CC1101_MCSM1        0x17U
#define CC1101_MCSM0        0x18U
#define CC1101_FOCCFG       0x19U
#define CC1101_BSCFG        0x1AU
#define CC1101_AGCCTRL2     0x1BU
#define CC1101_AGCCTRL1     0x1CU
#define CC1101_AGCCTRL0     0x1DU
#define CC1101_WOREVT1      0x1EU
#define CC1101_WOREVT0      0x1FU
#define CC1101_WORCTRL      0x20U
#define CC1101_FREND1       0x21U
#define CC1101_FREND0       0x22U
#define CC1101_FSCAL3       0x23U
#define CC1101_FSCAL2       0x24U
#define CC1101_FSCAL1       0x25U
#define CC1101_FSCAL0       0x26U
#define CC1101_RCCTRL1      0x27U
#define CC1101_RCCTRL0      0x28U
#define CC1101_FSTEST       0x29U
#define CC1101_PTEST        0x2AU
#define CC1101_AGCTEST      0x2BU
#define CC1101_TEST2        0x2CU
#define CC1101_TEST1        0x2DU
#define CC1101_TEST0        0x2EU

/* Status registers and command strobes. */
#define CC1101_PARTNUM      0x30U
#define CC1101_VERSION      0x31U
#define CC1101_FREQEST      0x32U
#define CC1101_LQI          0x33U
#define CC1101_RSSI         0x34U
#define CC1101_MARCSTATE    0x35U
#define CC1101_PKTSTATUS    0x38U
#define CC1101_RXBYTES      0x3BU
#define CC1101_PATABLE      0x3EU
#define CC1101_RX_FIFO      0x3FU

#define CC1101_SRES         0x30U
#define CC1101_SCAL         0x33U
#define CC1101_SRX          0x34U
#define CC1101_SIDLE        0x36U
#define CC1101_SFRX         0x3AU

#define CC1101_FRAME_LENGTH 19U
#define RX_PACKET_LEN        CC1101_FRAME_LENGTH

#define CC1101_INIT_OK                 0U
#define CC1101_INIT_VERSION_ERROR      1U
#define CC1101_INIT_READBACK_ERROR     2U
#define CC1101_INIT_RX_STATE_ERROR     3U
#define CC1101_SPI_TEST_OK             0U
#define CC1101_SPI_TEST_SINGLE_ERROR   1U
#define CC1101_SPI_TEST_BURST_ERROR    2U
#define CC1101_SPI_TEST_RX_STATE_ERROR 3U

#define CC1101_RX_NO_FRAME             0U
#define CC1101_RX_FRAME_READY          1U
#define CC1101_RX_FIFO_OVERFLOW        2U
#define CC1101_RX_ARGUMENT_ERROR       3U
#define CC1101_FRAME_QUEUE_DEPTH       4U
void CC1101_Exti(void);
void CC1101_NoExti(void);
uint8_t CC1101_InIt(void);
void CC1101_WriteReg(uint8_t addr,uint8_t data);
uint8_t  CC1101_ReadReg(uint8_t addr);
void CC1101_Strobe(uint8_t command);
void CC1101_SetRx(void );
uint8_t CC1101_ReadStatus(uint8_t addr);
void CC1101_WriteBurst(
    uint8_t address,
    const uint8_t *data,
    uint8_t length
);
void CC1101_ReadBurst(
    uint8_t address,
    uint8_t *data,
    uint8_t length
);
uint8_t CC1101_WriteReg_Check(uint8_t addr,uint8_t val);

void EXTI0_IRQHandler(void);
void CC1101_ReadFIFO(
    uint8_t address,
    uint8_t *buffer,
    uint8_t length
);
uint8_t CC1101_WaitPacket(uint32_t timeout_ms);
uint32_t CC1101_GetDroppedFrameCount(void);

uint8_t Board_CC1101_MisoRead(void);
extern uint8_t rx_buf[RX_PACKET_LEN];
extern volatile uint8_t rx_flag;
extern volatile uint8_t rx_error;
uint8_t Packet_Parse(const uint8_t *buffer, uint8_t length);


#endif
