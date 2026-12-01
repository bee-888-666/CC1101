#include "stm32f10x.h"   // Device header


void CC1101_CS(uint8_t BitValue)//设置片选CS引脚电平
{
    GPIO_WriteBit (GPIOA ,GPIO_Pin_4 ,(BitAction)BitValue);
    
}    

void spi_InIt(void)
{
    
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA|RCC_APB2Periph_SPI1|RCC_APB2Periph_AFIO,ENABLE );

    /* Set CSN high before PA4 becomes an output. */
    GPIO_SetBits(GPIOA, GPIO_Pin_4);
    
    //gpio初始化
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Mode=GPIO_Mode_Out_PP ;
    gpio.GPIO_Pin =GPIO_Pin_4 ;
    gpio.GPIO_Speed =GPIO_Speed_50MHz ;
    GPIO_Init (GPIOA ,&gpio);//推挽
    
    gpio.GPIO_Mode=GPIO_Mode_AF_PP ;
    gpio.GPIO_Pin =GPIO_Pin_5|GPIO_Pin_7   ;
    gpio.GPIO_Speed =GPIO_Speed_50MHz ;
    GPIO_Init (GPIOA ,&gpio);//复用推挽
    
    gpio.GPIO_Mode=GPIO_Mode_IN_FLOATING  ;
    gpio.GPIO_Pin =GPIO_Pin_6;
    gpio.GPIO_Speed =GPIO_Speed_50MHz ;
    GPIO_Init (GPIOA ,&gpio);//浮空

    
    //spi初始化
    SPI_InitTypeDef spi;
    spi.SPI_BaudRatePrescaler =SPI_BaudRatePrescaler_16;
    spi.SPI_CPHA =SPI_CPHA_1Edge;
    spi.SPI_CPOL =SPI_CPOL_Low;
    spi.SPI_CRCPolynomial =7;
    spi.SPI_DataSize =SPI_DataSize_8b;
    spi.SPI_Direction =SPI_Direction_2Lines_FullDuplex;//双通道
    spi.SPI_FirstBit =SPI_FirstBit_MSB;
    spi.SPI_Mode =SPI_Mode_Master;//主机模式
    spi.SPI_NSS =SPI_NSS_Soft;
    SPI_I2S_DeInit(SPI1);
    SPI_Init (SPI1 ,&spi);
    SPI_Cmd (SPI1 ,ENABLE );
    
    CC1101_CS (1);//默认空闲时高电平

}
static void CC1101_WaitReady(void)
{
    volatile uint32_t timeout = 200000U;

    while ((GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_6) != 0U) &&
           (timeout > 0U))
    {
        --timeout;
    }
}
/*引脚下拉，时序开始*/
void spi_start(void)
{
    CC1101_CS (0);
    CC1101_WaitReady();
}
/*引脚上拉，时序停止*/
void spi_stop(void)
{
    CC1101_CS (1);
}    

/*spi交换一字节数据*/
uint8_t Spi_SwapByte(uint8_t SendByte)
{
    while(SPI_I2S_GetFlagStatus(SPI1,SPI_I2S_FLAG_TXE)!=SET);
    SPI_I2S_SendData(SPI1,SendByte);
    
    while(SPI_I2S_GetFlagStatus(SPI1,SPI_I2S_FLAG_RXNE)!=SET);
    return SPI_I2S_ReceiveData(SPI1);
    
}
