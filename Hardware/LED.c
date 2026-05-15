#include "stm32f10x.h"                  // Device header

/**
  * 函    数：蜂鸣器初始化（PB12推挽输出，默认低电平=关闭）
  */
void Buzzer_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	GPIO_ResetBits(GPIOB, GPIO_Pin_12); // 默认低电平=关闭
}

/**
  * 函    数：蜂鸣器开启（高电平响）
  */
void Buzzer_ON(void)
{
	GPIO_SetBits(GPIOB, GPIO_Pin_12);
}

/**
  * 函    数：蜂鸣器关闭（低电平关）
  */
void Buzzer_OFF(void)
{
	GPIO_ResetBits(GPIOB, GPIO_Pin_12);
}

/**
  * 函    数：蜂鸣器翻转
  */
void Buzzer_Turn(void)
{
	if (GPIO_ReadOutputDataBit(GPIOB, GPIO_Pin_12) == 0)
		GPIO_SetBits(GPIOB, GPIO_Pin_12);
	else
		GPIO_ResetBits(GPIOB, GPIO_Pin_12);
}
