/**
 * @file  stepper_test.h
 * @brief 步进电机测试 —— LCD 显示通信状态 + 原始回传数据
 *
 * 使用方法:
 *   1. 在 main.c 顶部 #include "stepper_test.h"
 *   2. 在 APP_Task_100ms() 中调用 Stepper_Test_Run()
 *   3. LCD 显示电机通信测试结果
 */

#ifndef STEPPER_TEST_H
#define STEPPER_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

void Stepper_Test_Run(void);

#ifdef __cplusplus
}
#endif

#endif
