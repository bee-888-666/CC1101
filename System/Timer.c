#include "stm32f10x.h"                  // Device header

void Timer_Init(void)
{
    RCC_APB1PeriphClockCmd (RCC_APB1Periph_TIM2 ,ENABLE );//RCC内部时钟开启
    TIM_InternalClockConfig(TIM2 );//选择内部时钟
    TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStruct;//运行控制
    TIM_TimeBaseInitStruct.TIM_ClockDivision =TIM_CKD_DIV1 ;
    TIM_TimeBaseInitStruct.TIM_CounterMode =TIM_CounterMode_Up ;
    TIM_TimeBaseInitStruct.TIM_Period = 10000-1;//自动重装器
    TIM_TimeBaseInitStruct.TIM_Prescaler = 7200-1;//预分频器
    TIM_TimeBaseInitStruct.TIM_RepetitionCounter =0;
    
    TIM_TimeBaseInit(TIM2 ,&TIM_TimeBaseInitStruct);
    TIM_ITConfig(TIM2,TIM_IT_Update,ENABLE);
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel =TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd =ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority =2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority =1;
    NVIC_Init(&NVIC_InitStructure);
    
    TIM_Cmd(TIM2 ,ENABLE);//启动定时器
}
/*
void TIM2_IRQHandler(void )
{

    if (TIM_GetITStatus(TIM2,TIM_IT_Update )==SET )
    {
        TIM_ClearITPendingBit (TIM2,TIM_IT_Update );
    }
     
    
}
*/

