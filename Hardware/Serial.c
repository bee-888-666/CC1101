#include "stm32f10x.h" // Device header
#include <stdio.h>
#include <stdarg.h>

uint8_t Serial_TxPacket[4];
uint8_t Serial_RxPacket[4];
uint8_t Serial_RxFlag;

void Serial_Init(void)
{
    RCC_APB2PeriphClockCmd (RCC_APB2Periph_USART1 ,ENABLE);
    RCC_APB2PeriphClockCmd (RCC_APB2Periph_GPIOA ,ENABLE);//1、
    
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode =GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin =GPIO_Pin_9 ;
    GPIO_InitStructure.GPIO_Speed =GPIO_Speed_50MHz;
    GPIO_Init(GPIOA ,&GPIO_InitStructure);
    
    GPIO_InitStructure.GPIO_Mode =GPIO_Mode_IPU ;
    GPIO_InitStructure.GPIO_Pin =GPIO_Pin_10 ;
    GPIO_InitStructure.GPIO_Speed =GPIO_Speed_50MHz;
    GPIO_Init(GPIOA ,&GPIO_InitStructure);//2、
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB|RCC_APB2Periph_AFIO ,ENABLE );
    /*PB0\PB1初始化*/
    GPIO_InitTypeDef gpio;

    gpio.GPIO_Mode=GPIO_Mode_IPD  ;
    gpio.GPIO_Pin =GPIO_Pin_0 ;
    gpio.GPIO_Speed =GPIO_Speed_50MHz ;
    GPIO_Init (GPIOB ,&gpio);//上拉
    
    gpio.GPIO_Mode=GPIO_Mode_IPD  ;
    gpio.GPIO_Pin =GPIO_Pin_1 ;
    gpio.GPIO_Speed =GPIO_Speed_50MHz ;
    GPIO_Init (GPIOB ,&gpio);//下拉
    
    USART_InitTypeDef USART_InitStruct;//3、
    USART_InitStruct.USART_BaudRate =115200;//波特率
    USART_InitStruct.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无流控
    USART_InitStruct.USART_Mode = USART_Mode_Tx |USART_Mode_Rx ;//发送和接受模式
    USART_InitStruct.USART_Parity = USART_Parity_No;//无校验
    USART_InitStruct.USART_StopBits =USART_StopBits_1 ;//1位停止位
    USART_InitStruct.USART_WordLength =USART_WordLength_8b ;//8字节
    USART_Init(USART1 ,&USART_InitStruct);
    
    USART_ITConfig (USART1 ,USART_IT_RXNE,ENABLE );//4、中断开启
    
    NVIC_PriorityGroupConfig (NVIC_PriorityGroup_2 );
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel =USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd =ENABLE ;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority =1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority =1;
    NVIC_Init (&NVIC_InitStructure);//5、初始化，使能IQR通道
    
    USART_Cmd(USART1 ,ENABLE );//6、使能串口外设，就像打开空调开关
}
void Serial_SendByte(uint16_t Byte)
{
    while(USART_GetFlagStatus(USART1 ,USART_FLAG_TXE)==RESET) ;
    USART_SendData(USART1,Byte );
    while(USART_GetFlagStatus(USART1 ,USART_FLAG_TXE)==RESET) ;
}

void Serial_SendArry(uint8_t *Arry,uint16_t Length)
{
    uint8_t i;
    for(i=0;i<Length;i++){
       Serial_SendByte (Arry[i]); 
    }
}
void Serial_SendString(char *String)
{
    uint8_t i;
    for(i=0;String[i]!=0;i++)
    {
        Serial_SendByte(String[i]);
    }
}

int fputc(int ch,FILE *f)
    
{
    Serial_SendByte (ch);
    return ch;
}//print 转向

void Serial_Printf(char *format,...)
    
{
    char String[100];
    va_list arg;
    va_start (arg ,format);
    vsprintf (String ,format,arg);
    va_end(arg);
    Serial_SendString (String);
    

}

uint8_t Serial_GetRxFlag(void)
{ 
    if(Serial_RxFlag ==1)
    {
        Serial_RxFlag =0;
        return 1;
    }
    return 0;
}
/*
RXNE 标志
串口收到 1 个字节 → 硬件自动把 RXNE 置 1（标志：收到新数据了）
读取接收数据寄存器 DR 之后，硬件自动把 RXNE 清零。*/
void Serial_SendPacket(void)
{
    Serial_SendByte (0xFF);
    Serial_SendArry (Serial_TxPacket ,4);
    Serial_SendByte (0xFE);
    
}

static uint8_t RxState=0;
uint8_t pRxPacket=0;
void USART1_IRQHandler(void )//中断函数
{
    if (USART_GetITStatus (USART1 ,USART_IT_RXNE )==SET )
    {
        uint8_t RxData=USART_ReceiveData (USART1 );
      
        if(RxState ==0)
        {
            if(RxData ==0xFF){
                RxState =1;
                pRxPacket=0;
            }
        }else if(RxState ==1)
        {
            Serial_RxPacket [pRxPacket ]=RxData;
               
                pRxPacket ++;
           if(pRxPacket >=4){
                RxState=2;
           }
           
                
        }else if(RxState ==2)
        {
            if(RxData ==0xFE)
            {
                RxState =0;
                Serial_RxFlag =1;
            }
        }
        USART_ClearITPendingBit (USART1 ,USART_IT_RXNE );
        
    }
        
}
