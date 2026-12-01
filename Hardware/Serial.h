#ifndef __SERIAL_H
#define __SERIAL_H
#include <stdio.h>

extern uint8_t Serial_TxPacket[];
extern uint8_t Serial_RxPacket[];

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArry(uint8_t *Arry,uint16_t Length);
void Serial_SendString(char *String);
void Serial_Printf(char *format,...);
uint8_t Serial_GetRxFlag(void);

void Serial_SendPacket(void);

#endif
