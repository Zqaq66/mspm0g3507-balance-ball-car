/**
 * @file  camera_test.h
 * @brief K230 视觉模块测试 —— 在 LCD 上显示收到的钢球数据
 *
 * 使用方法:
 *   1. 在 main.c 顶部 #include "camera_test.h"
 *   2. 在 APP_Task_100ms() 中调用 Camera_Test_Run()
 *   3. LCD 上会显示: RX字节数 / 球坐标 / 偏移距离 / 追踪状态 / 帧计数
 *
 * 显示内容 (固定布局, 每 100ms 刷新):
 *   行0 — "CAMERA TEST"              标题
 *   行1 — "RX: XXXXX B"              累计接收字节数
 *   行2 — "X: XXX  Y: XXX"           球坐标
 *   行3 — "OFFSET: +XXXX mm"         偏移距离 mm (带符号)
 *   行4 — "STATUS: TRACKING/LOST"    追踪状态
 *   行5 — "FRAMES: XXXXX"            累计有效帧数
 */

#ifndef CAMERA_TEST_H
#define CAMERA_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 测试主函数 — 读取 Camera 数据并在 LCD 上显示
 *
 * @note  建议在 APP_Task_100ms() 中调用 (10 Hz 刷新 LCD)
 *        使用固定 LCD 区域, 不会清除其他显示内容
 */
void Camera_Test_Run(void);

#ifdef __cplusplus
}
#endif

#endif /* CAMERA_TEST_H */
