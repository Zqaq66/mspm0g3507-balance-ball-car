/*===========================================================================
 * 按键驱动 / Key Driver — 多按键支持
 *
 * 支持 4 个按键 (K1~K4) 的短按和长按检测，通过弱函数钩子按 key_id 分发。
 * Supports 4 keys (K1~K4) short/long press detection.
 * Weak function hooks dispatch by key_id so users can handle per-key in main.c.
 *
 * 使用弱函数钩子 / Weak function hooks:
 *   APP_Key_ShortPress_Hook(key_id) — 短按回调 / short press callback
 *   APP_Key_LongPress_Hook(key_id)  — 长按回调 / long press callback
 *===========================================================================*/

#include "key.h"
#include "buzzer.h"
#include "led.h"

/* 弱函数钩子默认实现 — 用户在 main.c 中重写
   Weak hook default implementations — user overrides in main.c */
__attribute__((weak)) void APP_Key_ShortPress_Hook(uint8_t key_id) { (void)key_id; }
__attribute__((weak)) void APP_Key_LongPress_Hook(uint8_t key_id)  { (void)key_id; }

/* 全局按键数组 — 初始化所有 4 个按键
   Global key array — initializes all 4 keys */
Key_t g_keys[KEY_COUNT] = {
    [KEY_ID_K1] = { .GPIOx = KEY_K1_PORT, .GPIO_Pin = KEY_K1_PIN, .state = KEY_STATE_RELEASED, .pressTime = 0, .debounceTime = 0 },
    [KEY_ID_K2] = { .GPIOx = KEY_K2_PORT, .GPIO_Pin = KEY_K2_PIN, .state = KEY_STATE_RELEASED, .pressTime = 0, .debounceTime = 0 },
    [KEY_ID_K3] = { .GPIOx = KEY_K3_PORT, .GPIO_Pin = KEY_K3_PIN, .state = KEY_STATE_RELEASED, .pressTime = 0, .debounceTime = 0 },
    [KEY_ID_K4] = { .GPIOx = KEY_K4_PORT, .GPIO_Pin = KEY_K4_PIN, .state = KEY_STATE_RELEASED, .pressTime = 0, .debounceTime = 0 },
};

/* 消抖时间（单位：ms） - Debounce time (ms) */
#define DEBOUNCE_DELAY 20

/**
 * @brief 按键扫描函数（非阻塞式） - Key scan function (non-blocking)
 * @param key         按键句柄指针 / Pointer to KeyHandle
 * @param currentTime 当前系统时间（ms）/ Current system time (ms)
 * @param longPressThreshold 长按时间阈值（ms）/ Long press threshold (ms)
 * @return KeyEvent   返回按键事件 / Returns key event
 */
KeyEvent Key_Scan(Key_t* key, uint32_t currentTime, uint32_t longPressThreshold) {
    uint8_t isPressed = 0;

    if (DL_GPIO_readPins(key->GPIOx, key->GPIO_Pin) == 0)
    {
        isPressed = 1;
    }

    switch (key->state) {
        case KEY_STATE_RELEASED:
            if (isPressed) {
                key->state = KEY_STATE_DEBOUNCE;
                key->debounceTime = currentTime;
            }
            break;

        case KEY_STATE_DEBOUNCE:
            if (currentTime - key->debounceTime >= DEBOUNCE_DELAY) {
                if (isPressed) {
                    key->state = KEY_STATE_PRESSED;
                    key->pressTime = currentTime;
                } else {
                    key->state = KEY_STATE_RELEASED;
                }
            }
            break;

        case KEY_STATE_PRESSED:
            if (!isPressed) {
                key->state = KEY_STATE_RELEASED;
                return KEY_EVENT_SHORT;
            } else if (currentTime - key->pressTime >= longPressThreshold) {
                key->state = KEY_STATE_LONG;
                return KEY_EVENT_LONG;
            }
            break;

        case KEY_STATE_LONG:
            if (!isPressed) {
                key->state = KEY_STATE_RELEASED;
            }
            break;
    }

    return KEY_EVENT_NONE;
}

/**
 * @brief 多按键统一处理 — 每 10ms 扫描全部 4 个按键
 *        Multi-key handler — scans all 4 keys every 10ms
 */
void Key_Handle(void)
{
    int16_t  LongPressThreshold = 700;
    static uint32_t lastTick = 0;
    uint32_t currentTick = Get_Time();

    if (currentTick - lastTick >= 10) {
        lastTick = currentTick;

        uint8_t i;
        for (i = 0; i < KEY_COUNT; i++)
        {
            KeyEvent event = Key_Scan(&g_keys[i], currentTick, LongPressThreshold);

            switch (event) {
                case KEY_EVENT_SHORT:
                    APP_Key_ShortPress_Hook(i); // 传入按键编号
                    break;
                case KEY_EVENT_LONG:
                    APP_Key_LongPress_Hook(i);  // 传入按键编号
                    break;
                default:
                    break;
            }
        }
    }
}
