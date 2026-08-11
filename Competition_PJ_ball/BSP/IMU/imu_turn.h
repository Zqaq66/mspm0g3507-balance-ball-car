/*===========================================================================
 * IMU 精准转向模块 — 弧线转弯 + 原地转弯
 *
 * 依赖: imu_uart_driver.h (IMU_GetEuler), app_motor.h (Motion_Car_Control)
 *
 * 使用方式 (弧线转弯):
 *   IMU_Turn_StartArc(90.0f, 200);   // 左转90°, 边走边转, 到位后直行
 *
 * 使用方式 (原地转弯):
 *   IMU_Turn_StartSpot(180.0f, 150); // 原地180°调头
 *
 * 完成通知 (两种方式任选):
 *   回调: IMU_Turn_SetDoneCallback(my_callback);
 *   轮询: if (IMU_Turn_JustFinished()) { ... }
 *
 * 仲裁: IMU_Turn_IsBusy()==true 时, Track_Line_Control 不应执行
 *===========================================================================*/

#ifndef __IMU_TURN_H__
#define __IMU_TURN_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*----------------------------------------------------------------------------
 * 完成回调
 *----------------------------------------------------------------------------*/

/* 转向结束原因 */
#define IMU_TURN_DONE_ARRIVED    0   /* 成功转到目标角度                  */
#define IMU_TURN_DONE_STOPPED    1   /* 被 IMU_Turn_Stop() 强制停止        */
#define IMU_TURN_DONE_IMU_OFF    2   /* IMU 离线, 异常退出                 */

/* 回调函数类型: void callback(uint8_t reason) */
typedef void (*IMU_Turn_DoneCallback)(uint8_t reason);

/* 注册完成回调 (在 Start 之前设置, 可为 NULL 表示不需要通知) */
void IMU_Turn_SetDoneCallback(IMU_Turn_DoneCallback cb);

/*----------------------------------------------------------------------------
 * 初始化
 *----------------------------------------------------------------------------*/
void IMU_Turn_Init(void);

/*----------------------------------------------------------------------------
 * 弧线转弯 — 边走边转, 画弧线, 到位后自动进入直行段保持航向
 *
 * @param angle_deg   目标转向角度 (度), 正=左转, 负=右转
 * @param base_speed  前进线速度 mm/s (如 200)
 * @return true=启动成功, false=IMU离线或模块正忙
 *----------------------------------------------------------------------------*/
bool IMU_Turn_StartArc(float angle_deg, int16_t base_speed);

/*----------------------------------------------------------------------------
 * 原地转弯 — 左右轮反向等速, 车体绕中心原地旋转, 到位后自动停车
 *
 * @param angle_deg   目标转向角度 (度), 正=左转(逆时针), 负=右转(顺时针)
 * @param turn_speed  旋转角速度 deg/s (如 180, 越大转得越快)
 * @return true=启动成功, false=IMU离线或模块正忙
 *----------------------------------------------------------------------------*/
bool IMU_Turn_StartSpot(float angle_deg, int16_t turn_speed);

/*----------------------------------------------------------------------------
 * 弧线转到位 + 直行直到找到线
 * 先弧线转到 angle_deg, 到位后直行, 传感器看到黑线就退出
 *
 * @param angle_deg   目标转向角度 (度), 正=左转, 负=右转
 * @param base_speed  前进线速度 mm/s
 * @return true=启动成功, false=IMU离线或模块正忙
 *----------------------------------------------------------------------------*/
bool IMU_Turn_StartArcUntilLine(float angle_deg, int16_t base_speed);

/*----------------------------------------------------------------------------
 * 传感器数据输入 (用于 StartArcUntilLine 检测黑线)
 *----------------------------------------------------------------------------*/

/* 喂入 8 路灰度传感器数据, 在收到传感器帧时调用 */
void IMU_Turn_FeedSensorData(const uint8_t data[8]);

/* 设置黑线检测阈值 (默认 80, 任一传感器超过此值=找到线) */
void IMU_Turn_SetLineThreshold(uint8_t threshold);

/*----------------------------------------------------------------------------
 * 驱动 & 状态 (每 10ms 调用一次)
 *----------------------------------------------------------------------------*/

/* 状态机驱动 (内部根据模式调用 Motion_Car_Control) */
void IMU_Turn_Tick(void);

/* 是否正在执行转向 */
bool IMU_Turn_IsBusy(void);

/* 强制停止 → 触发回调 (IMU_TURN_DONE_STOPPED) */
void IMU_Turn_Stop(void);

/* 本周期刚完成? 读后自动清零 (轮询方式使用) */
bool IMU_Turn_JustFinished(void);

/*----------------------------------------------------------------------------
 * 弧线转弯参数 (独立于原地转弯)
 *----------------------------------------------------------------------------*/

/* 弧线转向段 KP (默认 200, 高=快速转到位) */
void IMU_Turn_SetArcTurnGain(int16_t kp);

/* 弧线直行段 KP (默认 20, 低=不震荡) */
void IMU_Turn_SetArcStraightGain(int16_t kp);

/* 弧线转向段速度百分比 (默认 25, 低速更稳) */
void IMU_Turn_SetArcTurnSpeedPct(uint8_t pct);

/* 弧线直行段速度百分比 (默认 100) */
void IMU_Turn_SetArcStraightSpeedPct(uint8_t pct);

/* 弧线到位阈值 (默认 5.0°, |diff|小于此值→进入直行段) */
void IMU_Turn_SetArcArriveThreshold(float deg);

/* 弧线直行死区 (默认 3.0°, |diff|小于此值→z=0) */
void IMU_Turn_SetArcDeadband(float deg);

/*----------------------------------------------------------------------------
 * 原地转弯参数 (独立于弧线转弯)
 *----------------------------------------------------------------------------*/

/* 原地转向 KP (默认 300, 比弧线高, 原地需要更大力矩) */
void IMU_Turn_SetSpotGain(int16_t kp);

/* 原地到位阈值 (默认 3.0°, 比弧线更精确) */
void IMU_Turn_SetSpotArriveThreshold(float deg);

/* 原地最小角速度 (默认 30 deg/s, |z|低于此值强制给最小Z, 防止最后几度转不动) */
void IMU_Turn_SetSpotSpeedMin(int16_t min_z);

/*----------------------------------------------------------------------------
 * 调试接口
 *----------------------------------------------------------------------------*/

/* 目标 yaw (度) */
float   IMU_Turn_GetTargetYaw(void);

/* 当前与目标的差值 (度) */
float   IMU_Turn_GetCurrentDiff(void);

/* 弧线转弯: 转向段是否已到位 (进入直行段) */
bool    IMU_Turn_HasArrived(void);

/* 当前模式: 0=IDLE, 1=ARC, 2=SPOT */
uint8_t IMU_Turn_GetMode(void);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_TURN_H__ */
