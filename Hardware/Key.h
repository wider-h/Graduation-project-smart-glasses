#ifndef __KEY_H
#define __KEY_H

#include "stm32f10x.h"

// 按键定义
typedef enum {
    KEY_NONE   = 0,
    KEY_MASTER = 1,   // PB1  - 总开关（单击切换启用/关闭）
    KEY_RESET  = 2    // PB11 - 久坐恢复
} Key_t;

// 初始化按键GPIO（PB1/PB11，上拉输入）
void Key_Init(void);

// 非阻塞扫描：按键松手瞬间返回键码，无按键返回KEY_NONE
// 内置20ms消抖，不卡主循环
Key_t Key_GetPress(void);

// 查询按键是否正被按住
uint8_t Key_IsPressed(Key_t key);

#endif
