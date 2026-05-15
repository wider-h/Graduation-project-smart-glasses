#include "stm32f10x.h"                  // Device header
#include "Delay.h"
uint8_t sonogram_RxPacket[3];
uint8_t sonogram_RxFlag = 0;
uint8_t sonogram_Distance = 0;


/* -------- 引脚定义 -------- */
#define TRIG_PORT       GPIOA
#define TRIG_PIN        GPIO_Pin_9
#define ECHO_PORT       GPIOA
#define ECHO_PIN        GPIO_Pin_10

/* -------- 定时器参数：72MHz / 72 = 1MHz → 1us 计数 -------- */
#define TIM_PRESCALER   72-1
#define TIM_PERIOD      65535

/* -------- 声速换算：340m/s → 0.017 cm/us (往返) -------- */
#define SOUND_CM_PER_US 0.017f

/* -------- 超时时间（ms）-------- */
#define MEASURE_TIMEOUT 50      // 最大等待50ms（对应约8.5米，远超4米量程）

/* -------- 全局变量，存放最新测量结果 -------- */
volatile uint32_t g_ultrasonic_pulse_us = 0;   // 脉宽(us)
volatile uint8_t  g_ultrasonic_data_ready = 0;  // 数据有效标志

/* -------- 捕获状态机状态 -------- */
typedef enum {
    HCSR04_IDLE = 0,
    HCSR04_WAIT_RISING,
    HCSR04_WAIT_FALLING
} HCSR04_State;

volatile HCSR04_State capture_state = HCSR04_IDLE;  // 当前状态
volatile uint32_t trigger_timestamp = 0;             // 触发时刻（ms），用于超时检测

/* 外部声明：系统毫秒计数器（由SysTick中断递增） */
extern volatile uint32_t sys_tick_ms;

/* -------- 简单的微秒阻塞延时（仅用于Trig脉冲，20us很短暂）-------- */
static void delay_us(uint32_t us)
{
    uint32_t i;
    while(us--)
        for(i = 0; i < 8; i++);   // 72MHz 下循环8次约1us，需根据实际微调
}

/**
 * @brief  初始化超声波模块
 *         PA9  - 推挽输出 (Trig)
 *         PA10 - 浮空输入复用 TIM1_CH3 (Echo)
 *         定时器 TIM1 - 输入捕获，1us 精度
 */
void HCSR04_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    // 1. 开启时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_TIM1 | RCC_APB2Periph_AFIO, ENABLE);

    // 2. PA9 推挽输出（Trig）
    GPIO_InitStructure.GPIO_Pin = TRIG_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(TRIG_PORT, &GPIO_InitStructure);

    // 3. PA10 浮空输入（Echo），后会被复用为定时器通道
    GPIO_InitStructure.GPIO_Pin = ECHO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(ECHO_PORT, &GPIO_InitStructure);

    // 4. TIM1 时基：1us 计数
    TIM_TimeBaseStructure.TIM_Period = TIM_PERIOD;
    TIM_TimeBaseStructure.TIM_Prescaler = TIM_PRESCALER;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    // 5. 输入捕获通道3，初始设为上升沿捕获
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_3;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter = 0x00;   // 不滤波，若信号有毛刺可适当加大
    TIM_ICInit(TIM1, &TIM_ICInitStructure);

    // 6. 使能捕获中断（CC3）
    TIM_ITConfig(TIM1, TIM_IT_CC3, ENABLE);

    // 7. 配置 NVIC 中断优先级（根据实际项目调整）
    NVIC_InitTypeDef NVIC_InitStructure;
    NVIC_InitStructure.NVIC_IRQChannel = TIM1_CC_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 8. 使能定时器
    TIM_Cmd(TIM1, ENABLE);

    // 9. 初始状态：Trig 低电平
    GPIO_ResetBits(TRIG_PORT, TRIG_PIN);
    capture_state = HCSR04_IDLE;
}

/**
 * @brief  发送20us触发脉冲，并启动一次测量
 *         （不建议在主循环频繁调用，至少间隔60ms以上）
 */
void HCSR04_Trigger(void)
{
    if (capture_state != HCSR04_IDLE) return;  // 上次测量未完成则跳过

    // 发送 20us 高电平
    GPIO_SetBits(TRIG_PORT, TRIG_PIN);
    delay_us(20);
    GPIO_ResetBits(TRIG_PORT, TRIG_PIN);

    // 重置定时器计数，准备捕获
    TIM_SetCounter(TIM1, 0);
    // 确保捕获极性为上升沿
    TIM_ICInitTypeDef TIM_ICInitStructure;
    TIM_ICInitStructure.TIM_Channel = TIM_Channel_3;
    TIM_ICInitStructure.TIM_ICPolarity = TIM_ICPolarity_Rising;
    TIM_ICInitStructure.TIM_ICSelection = TIM_ICSelection_DirectTI;
    TIM_ICInitStructure.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    TIM_ICInitStructure.TIM_ICFilter = 0x00;
    TIM_ICInit(TIM1, &TIM_ICInitStructure);

    // 记录触发时刻，用于超时检测
    trigger_timestamp = sys_tick_ms;
    capture_state = HCSR04_WAIT_RISING;
}

/**
 * @brief  TIM1 捕获中断服务函数
 *         自动检测上升沿和下降沿，计算高电平脉宽
 */
void TIM1_CC_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_CC3) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_CC3);

        uint16_t capture_value = TIM_GetCapture3(TIM1);

        switch (capture_state)
        {
        case HCSR04_WAIT_RISING:
            // ---------- 上升沿 ----------
            // 清空计数器，从此刻开始计时
            TIM_SetCounter(TIM1, 0);
            // 切换为下降沿捕获
            TIM1->CCER |= TIM_CCER_CC3P;    // CC3P=1，下降沿捕获
            capture_state = HCSR04_WAIT_FALLING;
            break;

        case HCSR04_WAIT_FALLING:
            // ---------- 下降沿 ----------
            g_ultrasonic_pulse_us = capture_value;   // 高电平持续时间（us）
            g_ultrasonic_data_ready = 1;

            // 恢复为上升沿捕获，准备下一次测量
            TIM1->CCER &= ~TIM_CCER_CC3P;   // CC3P=0，上升沿捕获
            capture_state = HCSR04_IDLE;
            break;

        default:
            // IDLE 状态不应产生中断，忽略
            break;
        }
    }
}

/**
 * @brief  超时检查函数，需在主循环或定时中断（如SysTick）中每毫秒调用一次
 *         若触发后超过 MEASURE_TIMEOUT 仍未完成，则重置状态
 */
void HCSR04_TimeoutCheck(void)
{
    if (capture_state != HCSR04_IDLE)
    {
        if ((sys_tick_ms - trigger_timestamp) >= MEASURE_TIMEOUT)
        {
            // 超时，强制重置
            capture_state = HCSR04_IDLE;
            g_ultrasonic_data_ready = 0;   // 无有效数据
        }
    }
}

/**
 * @brief  获取最新距离（cm）
 * @return 距离值，若无新数据返回 -1.0f
 */
float HCSR04_GetDistance(void)
{
    float distance = -1.0f;

    if (g_ultrasonic_data_ready)
    {
        distance = (float)g_ultrasonic_pulse_us * SOUND_CM_PER_US;
        g_ultrasonic_data_ready = 0;    // 读取后清除标志
    }
    return distance;
}

//// 简单的微秒延时（粗略），可使用SysTick或者循环
//static void delay_us(uint32_t nus)
//{
//    uint32_t i;
//    for(; nus>0; nus--)
//        for(i=0; i<8; i++);  // 72MHz 下大约1us，需实际调整
//}

///**
//  * 函    数：串口初始化
//  * 参    数：无
//  * 返 回 值：无
//  */
//void Sonogram_Init(void)
//{
//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA,ENABLE);
//	
//	GPIO_InitTypeDef GPIO_InitStructure;
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
//	GPIO_Init(GPIOA, &GPIO_InitStructure);
//	
//	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
//	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
//	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
//	GPIO_Init(GPIOA, &GPIO_InitStructure);
//	
//	USART_InitTypeDef USART_InitStructure;
//	USART_InitStructure.USART_BaudRate = 9600;
//	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
//	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
//	USART_InitStructure.USART_Parity = USART_Parity_No;
//	USART_InitStructure.USART_StopBits = USART_StopBits_1;
//	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
//	USART_Init(USART1, &USART_InitStructure);
//	
//	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
//	
//	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
//	
//	NVIC_InitTypeDef NVIC_InitStructure;
//	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
//	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;	
//	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
//	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
//	NVIC_Init(&NVIC_InitStructure);
//	
//	USART_Cmd(USART1, ENABLE);
//	
//}

///**
//  * 函    数：串口发送一个字节
//  * 参    数：Byte 要发送的一个字节
//  * 返 回 值：无
//  */
//void Sonogram_SendByte(uint8_t Byte)
//{
//	USART_SendData(USART1, Byte);		//将字节数据写入数据寄存器，写入后USART自动生成时序波形
//	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);	//等待发送完成
//	/*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
//}

///**
//  * 函    数：串口发送一个数组
//  * 参    数：Array 要发送数组的首地址
//  * 参    数：Length 要发送数组的长度
//  * 返 回 值：无
//  */
//void Sonogram_SendArray(uint8_t *Array, uint16_t Length)
//{
//	uint16_t i;
//	for (i = 0; i < Length; i ++)		//遍历数组
//	{
//		Sonogram_SendByte(Array[i]);		//依次调用Serial_SendByte发送每个字节数据
//	}
//}

///**
//  * 函    数：串口发送一个字符串
//  * 参    数：String 要发送字符串的首地址
//  * 返 回 值：无
//  */
//void Sonogram_SendString(char *String)
//{
//	uint8_t i;
//	for (i = 0; String[i] != '\0'; i ++)//遍历字符数组（字符串），遇到字符串结束标志位后停止
//	{
//		Sonogram_SendByte(String[i]);		//依次调用Serial_SendByte发送每个字节数据
//	}
//}

///**
//  * 函    数：获取串口接收数据包标志位
//  * 参    数：无
//  * 返 回 值：串口接收数据包标志位，范围：0~1，接收到数据包后，标志位置1，读取后标志位自动清零
//  */
//uint8_t Sonogram_GetRxFlag(void)
//{
//	if (sonogram_RxFlag == 1)			//如果标志位为1
//	{
//		sonogram_RxFlag = 0;
//		return 1;					//则返回1，并自动清零标志位
//	}
//	return 0;						//如果标志位为0，则返回0
//}

///**
//  * 函    数：处理返回数值成易读
//  * 参    数：超声波原始数据
//  * 返 回 值：标准距离 单位mm
//  */
//uint16_t Sonogram_GetCmData(uint8_t Data[])
//{
//	return ((Data[0]<<16)+(Data[1]<<8)+ Data[2])/1000;
//}


///**
//  * 函    数：USART1中断函数
//  * 参    数：无
//  * 返 回 值：无
//  * 注意事项：此函数为中断函数，无需调用，中断触发后自动执行
//  *           函数名为预留的指定名称，可以从启动文件复制
//  *           请确保函数名正确，不能有任何差异，否则中断函数将不能进入
//  */
//void USART1_IRQHandler(void)
//{
//	static uint8_t pRxPacket = 0;	//定义表示当前接收数据位置的静态变量
//	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)		//判断是否是USART1的接收事件触发的中断
//	{
//		uint8_t RxData = USART_ReceiveData(USART1);				//读取数据寄存器，存放在接收的数据变量
//		
//		sonogram_RxPacket[pRxPacket] = RxData;	//将数据存入数据包数组的指定位置
//		pRxPacket ++;				//数据包的位置自增
//		if (pRxPacket >= 2)			//如果收够3个数据
//		{
//			sonogram_RxFlag = 1;			//接收数据包标志位置1，成功接收一个数据包
//		}
//		
//		USART_ClearITPendingBit(USART1, USART_IT_RXNE);		//清除标志位
//	}
//}










