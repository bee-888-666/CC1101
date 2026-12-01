#include "stm32f10x.h"
#include "Serial.h"
#include "spi.h"
#include "CC1101.h"
#include "Delay.h"
#include "protocol_math.h"
#include <string.h>


int main(void)
{
    uint8_t initResult;
    uint8_t marcState;
    uint8_t result;
    uint8_t i;
    uint8_t finalPac[14];
    uint8_t bitBuf[112];
    uint8_t decoded[6];
    uint8_t header[5];
    uint16_t crcResult;
    //接收三个副本
    typedef struct{
        uint8_t pkt[3][19];
        uint8_t cnt;
        uint8_t done;
    }SeqBucket_t;
    SeqBucket_t *b;

    Serial_Init();
    spi_InIt();

    initResult = CC1101_InIt();
    if (initResult != CC1101_INIT_OK)
    {
        Serial_Printf("CC1101 INIT FAIL: %d\r\n", initResult);
    }
/*
    partnum = CC1101_ReadStatus(CC1101_PARTNUM);
    version = CC1101_ReadStatus(CC1101_VERSION);
    Serial_Printf("PARTNUM=%02X VERSION=%02X\r\n", partnum, version);

    if ((partnum != 0x00U) || (version != 0x14U))
    {
        Serial_SendString("CC1101 ID FAIL\r\n");
        while (1)
        {
        }
    }*/

    CC1101_Exti();
    CC1101_SetRx();
    Delay_ms(10U);

    marcState = (uint8_t)(CC1101_ReadStatus(CC1101_MARCSTATE) & 0x1FU);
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
        while(!b->done ){
        CC1101_ReadFIFO(CC1101_RX_FIFO,rx_buf,19);
        if (!b->done && b->cnt < 3) {
            memcpy(b->pkt[b->cnt], rx_buf, 19);  /* 拷到第 cnt 行 */
            b->cnt++;
            if (b->cnt == 3) {
            b->done = 1;                  /* 三份收齐 */
            }
        }
    }

        if (result == CC1101_RX_FRAME_READY)
        {
        //表决头部
         uint8_t r1;
         uint8_t r2;
        if(b->pkt [0][1]==b->pkt [1][1] || b->pkt [0][1]==b->pkt [2][1]){r1=b->pkt [0][1];}
        else if(b->pkt [1][1]==b->pkt [2][1]){r1=b->pkt [1][1];}  
        else Serial_SendString("header1 wrong\r\n");
        if(b->pkt [0][2]==b->pkt [1][2] || b->pkt [0][2]==b->pkt [2][2]){r2=b->pkt [0][2];}
        else if(b->pkt [1][2]==b->pkt [2][2]){r2=b->pkt [1][2];} 
        else Serial_SendString("header2 wrong\r\n");
        for(i=0;i<b->cnt;i++){
                b->pkt [i][0]=0x02;
                b->pkt [i][1]=r1;
                b->pkt [i][2]=r2;b->pkt [i][3]=0x04;b->pkt [i][4]=0x03;         
        }//头部表决
        for(i=0;i<b->cnt ;i++){
                memcpy (finalPac,b->pkt [i]+5,14);
                memcpy(header,b->pkt [i],5);
                Math_Deinterleave(finalPac, bitBuf);//解交织
                Math_ViterbiDecode(bitBuf, decoded);//viterbi
                crcResult=Math_CRCheck(header,decoded ); 
                if(crcResult==1)
                    {
                        for (i = 0U; i < 6U; i++){
                        Serial_Printf(" %02X", decoded[i]);
                      }
                        break ;
                    
                    }//一轮结束               
        }
    }
        
        else if (result == CC1101_RX_FIFO_OVERFLOW)
        {
            Serial_SendString("FIFO OVERFLOW\r\n");
        }
        else
        {
            Serial_Printf(
                "WAIT TIMEOUT DROP=%u\r\n"
            );
        }
    }
}
