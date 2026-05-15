#ifndef __SONOGRAM_H__
#define __SONOGRAM_H__

extern uint8_t sonogram_RxPacket[3];
extern uint8_t sonogram_Distance;

extern volatile uint32_t g_ultrasonic_pulse_us;   // 脉宽(us)
extern volatile uint8_t  g_ultrasonic_data_ready; // 数据有效标志

void HCSR04_Init(void);
void HCSR04_Trigger(void);          // 发送一次测量触发（主循环定期调用）
float HCSR04_GetDistance(void);     // 获取最新距离 (cm)，无新数据返回 -1.0
void HCSR04_TimeoutCheck(void);     // 超时检查（每ms调用一次，可在SysTick中执行）

//void Sonogram_Init(void);
//void Sonogram_SendByte(uint8_t Byte);
//void Sonogram_SendArray(uint8_t *Array, uint16_t Length);
//void Sonogram_SendString(char *String);
//uint16_t Sonogram_GetCmData(uint8_t Data[]);

//uint8_t Sonogram_GetRxFlag(void);

#endif
