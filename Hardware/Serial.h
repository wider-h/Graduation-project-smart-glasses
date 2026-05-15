#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"

// 初始化USART2（PA2=TX, PA3=RX），baudrate常用115200/9600
void Serial_Init(uint32_t baudrate);

// 发送单个字节
void Serial_SendByte(uint8_t byte);

// 发送字符串（以\0结尾）
void Serial_SendString(char *str);

// 发送有符号整数（-2147483648 ~ 2147483647）
void Serial_SendNum(int32_t num);

// 发送浮点数，decimals为小数位数
void Serial_SendFloat(float num, uint8_t decimals);

// 发送数据（陀螺零偏/加速度计初值/超声波脉宽）
void Serial_SendInitData(void);

#endif
