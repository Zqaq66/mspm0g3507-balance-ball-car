#ifndef _KEY_H
#define _KEY_H

#include "ti_msp_dl_config.h"
#include "timer.h"
#include "led.h"
#include "usart.h"
#include "buzzer.h"

/* 按键数量 - Number of keys */
#define KEY_COUNT 4

/* 按键编号 - Key ID definitions */
#define KEY_ID_K1  0
#define KEY_ID_K2  1
#define KEY_ID_K3  2
#define KEY_ID_K4  3

/* 按键事件类型定义 - Key Event Type Definitions */
typedef enum {
    KEY_EVENT_NONE,     // 无事件 / No event
    KEY_EVENT_SHORT,    // 短按事件 / Short press event
    KEY_EVENT_LONG      // 长按事件 / Long press event
} KeyEvent;

/* 按键状态机状态 - Key State Machine States */
typedef enum {
    KEY_STATE_RELEASED,     // 按键释放状态 / Key is released
    KEY_STATE_DEBOUNCE,     // 消抖检测状态 / Debounce checking
    KEY_STATE_PRESSED,      // 确认按下状态 / Key is confirmed pressed
    KEY_STATE_LONG          // 长按已触发状态 / Long press triggered
} KeyState;

/* 按键句柄结构体 - Key Handle Structure */
typedef struct {
    GPIO_Regs* GPIOx;       // GPIO端口 / GPIO Port (e.g., GPIOA)
    uint32_t   GPIO_Pin;    // GPIO引脚 / GPIO Pin (e.g., GPIO_PIN_0)
    KeyState   state;       // 当前状态 / Current state
    uint32_t   pressTime;   // 按下时间点（单位：ms）/ Press timestamp (ms)
    uint32_t   debounceTime;// 消抖时间起点（单位：ms）/ Debounce start time (ms)
} Key_t;

/* 弱函数钩子——用户可在 main.c 中重写，key_id 为按键编号
   Weak hooks -- user can override in main.c, key_id is the key index */
void APP_Key_ShortPress_Hook(uint8_t key_id);
void APP_Key_LongPress_Hook(uint8_t key_id);

/* 全局按键数组 - Global key array */
extern Key_t g_keys[KEY_COUNT];

/* API */
KeyEvent Key_Scan(Key_t* key, uint32_t currentTime, uint32_t longPressThreshold);
void     Key_Handle(void);

#endif
