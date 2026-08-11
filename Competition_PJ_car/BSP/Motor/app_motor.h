/*===========================================================================
 * 速度闭环 PID 控制器
 *
 * 依赖: encoder 驱动 (encoder.h) + 底层 PWM (bsp_motor_pwm.h)
 *
 * 调用频率: PID_Tick() 每 10ms 一次, 由调度器驱动
 *===========================================================================*/

#ifndef __APP_MOTOR_H__
#define __APP_MOTOR_H__

#include "bsp_motor_pwm.h"
#include "encoder.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*----------------------------------------------------------------------------
 * 定点数缩放 (Q10 = 1/1024 分辨率)
 *----------------------------------------------------------------------------*/
#define PID_Q              10
#define PID_SCALE          (1 << PID_Q)       /* 1024 */

/*----------------------------------------------------------------------------
 * 车体参数 (用于 Motion_Car_Control 差速分解)
 *----------------------------------------------------------------------------*/
#define ENC_PULSE_PER_REV  (13 * 28)          /* 编码器: 13ppr * 28 减速比 */
#define WHEEL_DIAMETER_MM   65                /* 轮胎直径 mm */
#define CAR_HALF_TRACK_MM   120                /* 半轴距 mm (原 59.6, 四舍五入) */

/* Motion_Car_Control 预计算常数 (Q20 → Q10)
 * KX_Q20 = Q² × ENC_PULSE_PER_REV × 0.01 / (π × WHEEL_DIAMETER)
 *        = 1048576 × 364 × 0.01 / (π × 65) ≈ 18691
 * KZ_Q20 = Q² × (π/180 × CAR_HALF_TRACK) × ENC_PULSE_PER_REV × 0.01 / (π × WHEEL_DIAMETER)
 *        = 1048576 × (π/180 × 60) × 364 × 0.01 / (π × 65) ≈ 19572   */
#define KX_Q20              18691            /* V_x (mm/s) → Q20 pulses/10ms */
#define KZ_Q20              19572            /* V_z (°/s)  → Q20 pulses/10ms */

/*----------------------------------------------------------------------------
 * PID 参数 (全部 Q10 定点数)
 *----------------------------------------------------------------------------*/
typedef struct {
    int32_t kp;          /* 比例系数 Q10 (如 8.0 * 1024 = 8192) */
    int32_t ki;          /* 积分系数 Q10 */
    int32_t kd;          /* 微分系数 Q10 */
    int32_t i_max;       /* 积分饱和上限 Q10 (如 200 * 1024 = 204800) */
    int32_t out_max;     /* 输出上限 Q10  (如 1000 * 1024 = 1024000) */
} PID_Gains;

/*----------------------------------------------------------------------------
 * 单电机 PID 状态 (全部 Q10 定点数)
 *----------------------------------------------------------------------------*/
typedef struct {
    int32_t target;      /* 目标速度 Q10 (编码器脉冲/10ms) */
    int32_t actual;      /* 实际速度 Q10 (编码器脉冲/50ms) */
    int32_t error;       /* 当前误差 Q10 */
    int32_t i_sum;       /* 积分累加 Q10 */
    int32_t last_error;  /* 上次误差 Q10 (微分用) */
    int32_t output;      /* PID 输出 Q10 → PWM = output >> 10 */
    bool    active;      /* PID 是否激活 */
} PID_State;

/*----------------------------------------------------------------------------
 * 函数声明
 *----------------------------------------------------------------------------*/

/* 初始化电机和 PID */
void Motor_Init(void);
void PID_Init(void);

/* 设置 PID 增益 (运行时可调) */
void PID_SetGains(const PID_Gains *g);

/* 设置电机死区 PWM (左右独立, 出厂差异补偿) */
void PID_SetDeadZone(int16_t left, int16_t right);
int32_t PID_GetKp(void);
int32_t PID_GetKi(void);
int32_t PID_GetKd(void);
int16_t PID_GetDeadLeft(void);
int16_t PID_GetDeadRight(void);

/* 设置目标速度 Q10 (编码器脉冲/10ms * 1024) */
void PID_SetTarget(int32_t left, int32_t right);

/* PID 单步更新 — 在定时任务 (10ms) 中调用 */
void PID_Tick(void);

/* 停止并复位 */
void PID_Stop(void);

/* 获取调试数据 */
const PID_State* PID_GetLeft(void);
const PID_State* PID_GetRight(void);

/* 差速运动控制: V_x(线速度mm/s), V_z(角速度 °/s) */
void Motion_Car_Control(int16_t V_x, int16_t V_z);
void Motion_Stop(void);

/* 读取里程 (累计冲数, 调用后清零) */
void Get_Odometry(int32_t *l, int32_t *r);

#ifdef __cplusplus
}
#endif

#endif /* __APP_MOTOR_H__ */
