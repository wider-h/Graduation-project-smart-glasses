#include "stm32f10x.h"
#include "Serial.h"
#include "MPU6050.h"
#include "sonogram.h"

/**
  * 函    数：串口初始化
  * 参    数：baudrate — 波特率（如115200、9600）
  * 返 回 值：无
  * 说    明：配置PA2=TX(复用推挽)、PA3=RX(浮空输入)，使能USART2
  */
void Serial_Init(uint32_t baudrate)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    // PA2 = TX
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // PA3 = RX
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitTypeDef USART_InitStructure;
    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_Init(USART2, &USART_InitStructure);

    USART_Cmd(USART2, ENABLE);
}

/**
  * 函    数：发送一个字节
  * 参    数：byte — 要发送的字节（0~255）
  * 返 回 值：无
  * 说    明：阻塞发送，等待TXE标志
  */
void Serial_SendByte(uint8_t byte)
{
    USART_SendData(USART2, byte);
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
}

/**
  * 函    数：发送字符串
  * 参    数：str — 以\0结尾的字符串指针
  * 返 回 值：无
  */
void Serial_SendString(char *str)
{
    while (*str) Serial_SendByte(*str++);
}

/**
  * 函    数：发送有符号整数
  * 参    数：num — 要发送的整数（-2147483648 ~ 2147483647）
  * 返 回 值：无
  * 说    明：转换为十进制ASCII发送，负数带'-'号
  */
void Serial_SendNum(int32_t num)
{
    char buf[12];
    int i = 0;
    uint8_t neg = 0;
    if (num < 0) { neg = 1; num = -num; }
    do { buf[i++] = '0' + (num % 10); num /= 10; } while (num > 0);
    if (neg) buf[i++] = '-';
    while (i--) Serial_SendByte(buf[i]);
}

/**
  * 函    数：发送浮点数
  * 参    数：num — 要发送的浮点数
  * 参    数：decimals — 小数位数（如3表示0.001精度）
  * 返 回 值：无
  * 说    明：格式为"整数.小数"，如SendFloat(3.14,2)输出"3.14"
  */
void Serial_SendFloat(float num, uint8_t decimals)
{
    if (num < 0) { Serial_SendByte('-'); num = -num; }
    int32_t integer = (int32_t)num;
    Serial_SendNum(integer);
    Serial_SendByte('.');
    num -= (float)integer;
    for (uint8_t i = 0; i < decimals; i++) {
        num *= 10;
        uint8_t d = (uint8_t)num;
        Serial_SendByte('0' + d);
        num -= d;
    }
}

/**
  * 函    数：发送初始化诊断数据
  * 参    数：无
  * 返 回 值：无
  * 说    明：输出陀螺仪零偏、加速度计初值(g)、
  *         超声波脉宽(us)，用于上位机验证传感器状态
  */
void Serial_SendInitData(void)
{
    Serial_SendString("\r\n===== Init Data =====\r\n");

    // Serial_SendString("Gyro Zero: GX=");
    // Serial_SendNum(zero_GX);
    // Serial_SendString(" GY=");
    // Serial_SendNum(zero_GY);
    // Serial_SendString(" GZ=");
    // Serial_SendNum(zero_GZ);
    // Serial_SendString("\r\n");

    Serial_SendString("Accel Raw: AX=");
    Serial_SendNum(AX);
    Serial_SendString(" AY=");
    Serial_SendNum(AY);
    Serial_SendString(" AZ=");
    Serial_SendNum(AZ);
    Serial_SendString("\r\n");

    Serial_SendString("Accel (g): X=");
    Serial_SendFloat((float)AX / 2048.0f, 3);
    Serial_SendString(" Y=");
    Serial_SendFloat((float)AY / 2048.0f, 3);
    Serial_SendString(" Z=");
    Serial_SendFloat((float)AZ / 2048.0f, 3);
    Serial_SendString("\r\n");

    Serial_SendString("Ultrasonic pulse: ");
    Serial_SendNum((int32_t)g_ultrasonic_pulse_us);
    Serial_SendString(" us\r\n");

    Serial_SendString("=====================\r\n\r\n");
}
