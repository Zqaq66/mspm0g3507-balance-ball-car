/*===========================================================================
 * 协作式任务调度器 / Cooperative Task Scheduler
 *
 * 使用方法 / How to use:
 *   1. 在 main.c 中实现 APP_Task_100ms() 和 APP_Task_10ms()（覆盖弱函数）
 *   2. 如需添加更多任务，在本文件的 tasks[] 数组中添加新条目
 *   3. 在主循环中调用 Scheduler_Run()
 *
 *   Define your task functions in main.c (override weak defaults).
 *   Add more tasks by adding entries to tasks[] array below.
 *===========================================================================*/

#include "task.h"

/* 默认弱任务函数——用户可在 main.c 中重写
   Default weak task functions -- user can override in main.c */
__attribute__((weak)) void APP_Task_100ms(void) {}
__attribute__((weak)) void APP_Task_10ms(void)  {}
__attribute__((weak)) void APP_Task_1000ms(void)  {}
__attribute__((weak)) void APP_Task_20ms(void)  {}
	
/* 任务注册表 / Task registry
   格式: {间隔ms, 上次调用时间戳(初始填0), 任务函数指针}
   Format: {interval_ms, last_call(init 0), task_function_pointer}
   高频任务排前面, 减少阻塞延迟 / High-frequency tasks first */
Task tasks[] = {
    {10,  0, APP_Task_10ms},   // 10ms  PID 控制, 最优先
    {20,  0, APP_Task_20ms},   // 20ms  按键检测
    {100, 0, APP_Task_100ms},  // 100ms LCD 刷新(实际 200ms 一次)
	{1000,0, APP_Task_1000ms},
};

void Scheduler_Run(void) 
{
    uint32_t now = Get_Time();  // 获取当前时间戳 / Get current timestamp
    for(int i=0; i<sizeof(tasks)/sizeof(Task); i++) 
	{
        // 计算时间差（自动处理32位溢出）/ Calculate time diff (auto handle 32-bit overflow)
        if(now - tasks[i].last_call >= tasks[i].interval) 
		{
            tasks[i].task();                      // 执行任务 / Execute task
            tasks[i].last_call += tasks[i].interval; // 按间隔推进, 防累积漂移
        }
    }
}
