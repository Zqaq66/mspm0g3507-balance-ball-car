/**
 * @file  imu_test.h
 * @brief IMU 陀螺仪测试模块 —— 在 LCD 上显示传感器数据
 *
 * 使用方法:
 *   1. 在 main.c 顶部 #include "imu_test.h"
 *   2. 在 APP_Task_100ms() 或 APP_Task_1000ms() 中调用 IMU_Test_Run()
 *   3. 可选: 在 APP_Key_LongPress_Hook() 中调用 IMU_Test_Calibrate() 校准
 *
 * 显示内容 (自动轮流切换):
 *   页0 — 欧拉角 (Roll / Pitch / Yaw) 单位: 度
 *   页1 — 角速度 (Gyro X / Y / Z)    单位: rad/s
 *   页2 — 加速度 (Accel X / Y / Z)   单位: g
 *
 * 不会修改任何现有代码文件。
 */

#ifndef IMU_TEST_H
#define IMU_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 测试主函数 — 读取 IMU 数据并在 LCD 上显示
 * @note  建议在 APP_Task_100ms() 或 APP_Task_1000ms() 中调用
 *        自动轮播 3 个显示页，每 ~2 秒切换
 *        传感器离线时显示 "IMU OFFLINE"
 */
void IMU_Test_Run(void);

/**
 * @brief 触发 IMU 校准 (阻塞 7 秒!)
 * @return 0=成功, -1=超时, >0=错误码
 * @note  放在 APP_Key_LongPress_Hook() 中使用
 *        校准期间会阻塞，不要在调度器任务中调用
 */
int  IMU_Test_Calibrate(void);

#ifdef __cplusplus
}
#endif

#endif /* IMU_TEST_H */
