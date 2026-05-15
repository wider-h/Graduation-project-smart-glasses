#include "stm32f10x.h"
#include "Key.h"

// 引用主循环中的系统毫秒计数器
extern volatile uint32_t sys_tick_ms;

// 按键去抖时间(ms)
#define KEY_DEBOUNCE_MS  30

// 按键引脚
#define KEY1_PORT  GPIOA
#define KEY1_PIN   GPIO_Pin_11
#define KEY2_PORT  GPIOA
#define KEY2_PIN   GPIO_Pin_12

// 按键状态机
typedef enum {
    KS_IDLE = 0,       // 等待按下
    KS_DOWN,           // 按下消抖中
    KS_HOLD,           // 按住中
    KS_UP              // 松手消抖中（松手瞬间返回键码）
} KeyState_t;

static struct {
    KeyState_t  state;
    uint32_t    timestamp;   // 状态切换时刻(ms)
    uint8_t     pin;         // 引脚编号（用于读取）
    GPIO_TypeDef *port;
    uint16_t    pinMask;
} key1, key2;

// 读取按键电平（按下=LOW=0）
static uint8_t read_pin(GPIO_TypeDef *port, uint16_t pinMask)
{
    return (GPIO_ReadInputDataBit(port, pinMask) == 0);
}

// 处理单个按键状态机，返回是否刚松手
static uint8_t key_process(uint8_t pin_state, KeyState_t *state, uint32_t *timestamp)
{
    uint32_t now = sys_tick_ms;

    switch (*state) {
    case KS_IDLE:
        if (pin_state) {
            *state = KS_DOWN;
            *timestamp = now;
        }
        break;

    case KS_DOWN:
        if (!pin_state) {
            *state = KS_IDLE;   // 抖动，回退
        } else if ((now - *timestamp) >= KEY_DEBOUNCE_MS) {
            *state = KS_HOLD;
        }
        break;

    case KS_HOLD:
        if (!pin_state) {
            *state = KS_UP;
            *timestamp = now;
        }
        break;

    case KS_UP:
        if (pin_state) {
            *state = KS_HOLD;   // 抖动，回退
        } else if ((now - *timestamp) >= KEY_DEBOUNCE_MS) {
            *state = KS_IDLE;
            return 1;           // 松手确认，返回键码
        }
        break;
    }
    return 0;
}

/**
  * 函    数：按键初始化
  * 说    明：PB1/PB11上拉输入
  */
void Key_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin = KEY1_PIN | KEY2_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    key1.state = KS_IDLE; key1.timestamp = 0;
    key2.state = KS_IDLE; key2.timestamp = 0;
}

/**
  * 函    数：非阻塞按键扫描
  * 返 回 值：刚松手的按键码，无按键返回KEY_NONE
  * 说    明：需在主循环中高频调用（≥100Hz）
  */
Key_t Key_GetPress(void)
{
    uint8_t k1 = read_pin(KEY1_PORT, KEY1_PIN);
    uint8_t k2 = read_pin(KEY2_PORT, KEY2_PIN);

    if (key_process(k1, &key1.state, &key1.timestamp))
        return KEY_MASTER;

    if (key_process(k2, &key2.state, &key2.timestamp))
        return KEY_RESET;

    return KEY_NONE;
}

/**
  * 函    数：查询按键是否正被按住
  * 参    数：key — KEY_MASTER 或 KEY_RESET
  * 返 回 值：1=按住, 0=松开
  */
uint8_t Key_IsPressed(Key_t key)
{
    if (key == KEY_MASTER)
        return (key1.state == KS_HOLD);
    if (key == KEY_RESET)
        return (key2.state == KS_HOLD);
    return 0;
}
