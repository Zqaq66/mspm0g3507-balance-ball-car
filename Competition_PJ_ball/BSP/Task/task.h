#ifndef	__TASK_H__
#define __TASK_H__

#include "ti_msp_dl_config.h"
#include "timer.h"

/* 任务结构体 / Task structure */
typedef struct {
    uint32_t interval;    // 任务执行间隔（单位：ms）/ Task execution interval (unit: ms)
    uint32_t last_call;   // 上次执行时间戳 / Last execution timestamp
    void (*task)(void);   // 任务函数指针 / Task function pointer
} Task;

/* 调度器主函数，放在 while(1) 中循环调用 / Scheduler main function, call in while(1) loop */
void Scheduler_Run(void);

/* 由用户定义的任务函数（弱函数，用户可重写）
   User-defined task functions (weak, user can override) */
void APP_Task_100ms(void);
void APP_Task_10ms(void);

#endif
