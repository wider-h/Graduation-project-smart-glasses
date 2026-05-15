#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "MPU6050.h"
#include "sonogram.h"
#include "My_time.h"
#include "Data_Manage.h"
#include "LED.h"
#include "Key.h"
#include "Serial.h"

uint8_t ID;								//定义用于存放ID号的变量
float ax, ay, az, gx, gy, gz;			//定义用于存放各个易读数据的变量

volatile uint32_t sys_tick_ms = 0;   // 全局变量，在 SysTick_Handler 中递增

// SysTick 中断（1ms计时）
void SysTick_Handler(void)
{
    sys_tick_ms++;
}

int main(void)
{

	/*模块初始化*/

	Delay_ms(500);     // 等待设备静止
	OLED_Init();			//OLED初始化
	HCSR04_Init();			//超声波模块初始化
	// Buzzer_Init();			//蜂鸣器初始化
	Key_Init();			//按键初始化
	MPU6050_Init();			//MPU6050初始化（I2C2）

	DataManage_Init();		//数据管理初始化（内部调用MPU6050零偏校准）

	Timer_Init();			//启动50ms定时中断（TIM2_IRQHandler中读取MPU6050数据）

	Buzzer_Init();			//蜂鸣器初始化

	// Serial_Init(115200);     // 串口初始化（PA2=TX, PA3=RX）
	// Serial_SendInitData();   // 发送陀螺仪零偏和超声波初始数据

  SysTick_Config(SystemCoreClock / 1000);   // 1ms

  uint32_t last_trigger_time = 0;
  uint32_t last_attitude_time = 0;
	Attitude_t att;

	while (1)
	{
    // 按键扫描（高频调用，供内部状态机消抖）
    Key_t key = Key_GetPress();
    if (key != KEY_NONE) DataManage_ProcessKey(key);

    // 超声波超时检查
    HCSR04_TimeoutCheck();
    // 每 60ms 触发一次测距
    if (sys_tick_ms - last_trigger_time >= 60)
    {
      last_trigger_time = sys_tick_ms;
      HCSR04_Trigger();
    }

    // 每50ms：姿态解算 + OLED刷新
    if (sys_tick_ms - last_attitude_time >= 50)
    {
        last_attitude_time = sys_tick_ms;
        DataManage_Update();

        att = DataManage_GetAttitude();

        // // 第1行：眼镜状态 + 姿态提示
        // if (!DataManage_IsEnabled()) {
        //     OLED_ShowString(1, 1, "  OFF  ");
        // } else {
        //     PostureStatus_t status = DataManage_GetPostureStatus();
        //     switch (status) {
        //         case POSTURE_NORMAL:         OLED_ShowString(1, 1, "Normal "); break;
        //         case POSTURE_HEAD_TILT:      OLED_ShowString(1, 1, "Wai Tou"); break;
        //         case POSTURE_HEAD_FORWARD:   OLED_ShowString(1, 1, "Di Tou "); break;
        //         case POSTURE_DISTANCE_TOO_CLOSE: OLED_ShowString(1, 1, "Tai Jin"); break;
        //         case POSTURE_DISTANCE_TOO_FAR:   OLED_ShowString(1, 1, "Tai Yua"); break;
        //     }
        // }

        // // 第3/4行：滤波后角度
        // OLED_ShowString(3, 1, "Pitch:");
        // OLED_ShowSignedNum(3, 7, (int32_t)(att.Pitch * 100), 5);
        // OLED_ShowString(4, 1, "Roll :");
        // OLED_ShowSignedNum(4, 7, (int32_t)(att.Roll * 100), 5);

        // float dist = HCSR04_GetDistance();
        // if (dist >= 0.0f) {
        //     OLED_ShowString(2, 1, "dist :");
        //     OLED_ShowSignedNum(2, 7, (int)(dist*10), 5);
        // }
    }
	}
}
