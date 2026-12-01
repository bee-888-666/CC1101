#ifndef __SPI_H
#define __SPI_H

void CC1101_CS(uint8_t BitValue);
void spi_InIt(void);
void spi_start(void);
void spi_stop(void);
uint8_t Spi_SwapByte(uint8_t SendByte);


#endif
