#include "timer.h"

volatile uint32_t systick_counter = 0;

/* 用户 SysTick 钩子，每1ms在中断上下文中调用
   User SysTick hook, called every 1ms in ISR context
   使用 __attribute__((weak)) 允许用户在 main.c 中重写
   Use __attribute__((weak)) to allow user override in main.c */
__attribute__((weak)) void APP_SysTick_Hook(void) {}

void TIMER_0_INST_IRQHandler(void)
{
    switch( DL_TimerG_getPendingInterrupt(TIMER_0_INST) )
    {
        case DL_TIMER_IIDX_ZERO:
            systick_counter++; // 每1ms+1 / +1 per millisecond
            APP_SysTick_Hook(); // 用户钩子（默认空）/ User hook (empty by default)
            break;

        default:
            break;
    }

}

uint32_t Get_Time(void)
{
    return systick_counter;
}
