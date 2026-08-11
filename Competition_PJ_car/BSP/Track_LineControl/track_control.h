/*===========================================================================
 * 八路灰度传感器巡线控制模块
 *
 * 算法: 平方加权质心 + PD 转向控制 + 弯道自适应降速
 *
 * 依赖: app_motor.h (Motion_Car_Control)
 *
 * 使用方式:
 *   1. 初始化调用 Track_Control_Init()
 *   2. 在 APP_Task_10ms() 中调用:
 *        if (recv_flag == 1) {
 *            memcpy(Track_Data, recv_buff+2, 8);
 *            recv_flag = 0;
 *            Track_Line_Control(Track_Data, base_speed);
 *        }
 *
 * 坐标系约定:
 *   - 传感器 data[0]=最左, data[7]=最右
 *   - 位置 pos: 0~700, 中心=350
 *   - 误差 error > 0: 线偏左 → 需左转 → Z > 0
 *   - Motion_Car_Control(V_x, V_z): V_z>0 左转
 *===========================================================================*/

#ifndef __TRACK_CONTROL_H__
#define __TRACK_CONTROL_H__

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*----------------------------------------------------------------------------
 * 公共 API
 *----------------------------------------------------------------------------*/

/* 停车原因 */
#define TRACK_STOP_LOST_LINE      0
#define TRACK_STOP_SHARP_TIMEOUT  1
#define TRACK_STOP_MANUAL         2
#define TRACK_STOP_WIDE_LINE      3   /* 检测到宽线 (三倍线宽) */
#define TRACK_STOP_YAW_LAP        4   /* yaw累积满一周 */
#define TRACK_STOP_STRAIGHT_MODE  5   /* 直道模式停车 */
#define TRACK_STOP_LAP_MODE       6   /* 单圈模式停车 */

typedef void (*Track_StopCallback)(uint8_t reason);
void Track_SetStopCallback(Track_StopCallback cb);

/* 初始化巡线控制模块 (清空内部状态) */
void Track_Control_Init(void);

/*----------------------------------------------------------------------------
 * Track_Line_Control — 核心控制函数 (每收到一帧传感器数据调用一次)
 *
 * @param data[8]     8 路灰度传感器原始值 (0~255, 越大越黑)
 *                     data[0]=最左, data[7]=最右
 * @param base_speed  基础前进速度 (mm/s), 弯道会自动降低
 *
 * 内部调用 Motion_Car_Control(speed, Z) 控制电机,
 * 丢线时会自动处理 (短丢保持,Z渐变; 长丢停车)
 *----------------------------------------------------------------------------*/
void Track_Line_Control(uint8_t data[8], int16_t base_speed);

/*----------------------------------------------------------------------------
 * 参数配置 (运行时随时可调)
 *----------------------------------------------------------------------------*/

/* 设置转向 PD 参数
 * @param kp 比例增益 Q10 (默认 300 → gain≈0.29)
 * @param kd 微分增益 Q10 (默认 600 → gain≈0.59) */
void Track_SetSteeringGains(int32_t kp, int32_t kd);

/* 设置直线段 PD 增益（|error| < 切换阈值时自动使用）
 * 用于抑制直线段微振，默认 kp=300, kd=500
 * @param kp 比例增益 Q10
 * @param kd 微分增益 Q10 */
void Track_SetStraightGains(int32_t kp, int32_t kd);

/* 设置误差切换阈值（默认 80，范围 1~350）
 * 便捷入口: 设置此值自动派生过渡带 low=T/2, high=T*3/2
 * |error| < low          → 纯直线段软增益
 * low ≤ |error| < high   → 线性插值过渡
 * |error| ≥ high         → 纯弯道段激进增益
 * 如需精确控制过渡带，使用 Track_SetGainTransitionBand() */
void Track_SetGainSwitchThreshold(int16_t threshold);

/* 手动设置增益过渡带 (默认 low=40, high=120)
 * 设 low == high 可退化回硬阈值切换 (调试用) */
void Track_SetGainTransitionBand(int16_t low, int16_t high);

/* 设置 D 项低通滤波强度（0=不滤波, 1~8 越大滤波越强，默认 3）
 * 一阶 IIR 滤波器，平滑传感器帧间抖动 */
void Track_SetDFilterStrength(uint8_t strength);

/* 弯道区 D 滤波自适应降强 (默认启用)
 * 启用后 |error| ≥ transition_high 时滤波强度自动-1, 加速弯道 D 响应 */
void Track_SetDCurveAdaptive(bool enable);

/* 设置弯道最大降速比例
 * @param percent 0~100, 0=弯道不减速, 100=急弯可停车 (默认 50) */
void Track_SetCurveSpeedReduce(uint8_t percent);

/* 设置噪声阈值 (低于此值的传感器读数当噪声忽略)
 * @param threshold 0~255 (默认 30) */
void Track_SetNoiseThreshold(uint8_t threshold);

/* 停车 + 清空内部状态
 * (丢线后会自动调用, 也可手动调用强制停车) */
void Track_Control_Stop(void);

/*----------------------------------------------------------------------------
 * 急转弯特判 (直角弯专用)
 *----------------------------------------------------------------------------*/

/* 启用/禁用急转弯特判 (默认启用)
 * 禁用后所有弯道均使用普通 PD, 直角弯可能转不过去 */
void Track_SetSharpTurnEnable(bool enable);

/* 一键设置急转弯参数
 * @param entry_err  进入预判的 |error| 阈值 (默认 250, 范围 0~350)
 *                   线到边缘时提前进入急转准备, 争取不丢线
 * @param active_err 确认急弯的 |error| 阈值 (默认 300)
 * @param exit_err   退出急转弯的 |error| 阈值 (默认 150, 必须 < entry_err)
 *                   滞回设计: entry > exit, 防止在边界反复跳变
 * @param sharp_z    急转弯时的固定转向角速度 deg/s (默认 380)
 * @param speed_pct  急转弯时的速度百分比 0~100 (默认 40) */
void Track_SetSharpTurnParams(int16_t entry_err, int16_t active_err,
                              int16_t exit_err, int16_t sharp_z,
                              uint8_t speed_pct);

/* 设置直角弯检测阈值
 * 传感器从左侧或右侧边界向内连续 >=3 个超过此值 → 判定为直角弯
 * @param threshold 0~255 (默认 200) */
void Track_SetSharpDetectThreshold(int16_t threshold);

/*----------------------------------------------------------------------------
 * 宽线检测停车 (三倍线宽)
 *----------------------------------------------------------------------------*/

/* 启用/禁用宽线检测停车 (默认启用) */
void Track_SetWideLineStopEnable(bool enable);

/* 设置宽线检测参数
 * @param threshold 传感器值阈值 (默认 80, 大于此值视为"看到线")
 * @param min_count 最少传感器数 (默认 3, 达到此数触发停车) */
void Track_SetWideLineParams(uint8_t threshold, uint8_t min_count);
void Track_SetWideLineMaskMs(uint16_t ms);             /* 启动后屏蔽宽线时间(ms), 0=不屏蔽 */

/*----------------------------------------------------------------------------
 * Yaw 一周停车 (宽线检测到 → 累积yaw → 满360°触发)
 *----------------------------------------------------------------------------*/

/* 启用/禁用 yaw 一周停车 */
void Track_SetYawLapStopEnable(bool enable);

/* 设置 yaw 累积阈值 (默认 350.0 度) */
void Track_SetYawLapThreshold(float degrees);

/* 手动启动 yaw 追踪 (记录起始角度, 开始累积) */
void Track_StartYawTracking(void);

/* yaw 累积检测 (每 10ms 调用, 内部有 yaw_tracking 守卫) */
void Track_Yaw_Tick(void);

/*----------------------------------------------------------------------------
 * 只巡直线模式 (K2 独立控制)
 *----------------------------------------------------------------------------*/

void StraightMode_Init(void);
void StraightMode_Start(void);
void StraightMode_Stop(void);
bool StraightMode_IsActive(void);
void StraightMode_Tick(void);                   /* 每10ms: 速度阶梯+状态机 */
int16_t StraightMode_GetSpeed(void);            /* 当前目标速度, 给巡线用 */
void StraightMode_FeedError(int16_t abs_error); /* 喂入|error|用于弯道检测 */

void StraightMode_SetTargetSpeed(int16_t mm_s);
void StraightMode_SetAccelStep(int16_t step);       /* 每10ms加速增量 默认3 */
void StraightMode_SetDecelStep(int16_t step);       /* 每10ms减速减量 默认5 */
void StraightMode_SetMaxAccel(float g);             /* 最大加速度(g) 默认0.15 */
void StraightMode_SetCurveErrorThreshold(int16_t);  /* 弯道检测|error|阈值 默认50 */
void StraightMode_SetCurveConfirmTicks(uint8_t);          /* Track模式连续确认tick 默认8 */
void StraightMode_SetCurveDetectMode(uint8_t mode);        /* 0=Track传感器 1=陀螺仪yaw 默认0 */
void StraightMode_SetGyroAngleThreshold(float degrees);    /* Gyro模式yaw偏移阈值(度) 默认10.0 */
void StraightMode_SetGyroAngleConfirmTicks(uint8_t ticks); /* Gyro模式连续确认tick 默认5 */
void StraightMode_SetMonotonicCheck(bool enable);           /* 单调递增检查 默认启用 */

/* StraightMode 数值读取 */
int16_t  StraightMode_GetTargetSpeed(void);
int16_t  StraightMode_GetAccelStep(void);
int16_t  StraightMode_GetDecelStep(void);
float    StraightMode_GetMaxAccel(void);
uint8_t  StraightMode_GetCurveDetectMode(void);
int16_t  StraightMode_GetCurveErrorThreshold(void);
uint8_t  StraightMode_GetCurveConfirmTicks(void);
float    StraightMode_GetGyroAngleThreshold(void);
uint8_t  StraightMode_GetGyroAngleConfirmTicks(void);
bool     StraightMode_GetMonotonicCheck(void);

/*----------------------------------------------------------------------------
 * K3 缓启缓停单圈模式 (宽线+陀螺仪360°同时满足才停车)
 *----------------------------------------------------------------------------*/

void LapMode_Init(void);
void LapMode_Start(void);
void LapMode_Stop(void);
bool LapMode_IsActive(void);
void LapMode_Tick(void);                         /* 每10ms: 加速度监测+速度阶梯+yaw累积+状态机 */
int16_t LapMode_GetSpeed(void);                  /* 当前目标速度 */
void LapMode_FeedSensor(uint8_t data[8]);        /* 每帧传感器: 宽线检测+触发判断 */
bool LapMode_IsWideLineFrame(uint8_t data[8]);   /* 当前帧是否宽线, 跳过巡线用 */

void LapMode_SetTargetSpeed(int16_t mm_s);       /* 巡航速度, 默认 400 */
void LapMode_SetAccelStep(int16_t step);         /* 每10ms加速增量, 默认 3 */
void LapMode_SetDecelStep(int16_t step);         /* 每10ms减速减量, 默认 8 */
void LapMode_SetMaxAccel(float g);               /* 最大加速度(g), 默认 0.15 */
void LapMode_SetYawThreshold(float degrees);     /* yaw累积阈值(度), 默认 350 */
void LapMode_SetWideLineThreshold(uint8_t th);   /* 宽线传感器阈值, 默认 80 */
void LapMode_SetWideLineMinCount(uint8_t n);     /* 宽线最少传感器数, 默认 3 */
void LapMode_SetWideMaskMs(uint16_t ms);         /* 启动后屏蔽宽线时间(ms), 默认 2000 */

/* LapMode 数值读取 */
int16_t  LapMode_GetTargetSpeed(void);
int16_t  LapMode_GetAccelStep(void);
int16_t  LapMode_GetDecelStep(void);
float    LapMode_GetMaxAccel(void);
float    LapMode_GetYawThreshold(void);
uint8_t  LapMode_GetWideLineThreshold(void);
uint8_t  LapMode_GetWideLineMinCount(void);
uint16_t LapMode_GetWideMaskMs(void);

/*----------------------------------------------------------------------------
 * 参数读取接口 (调参用)
 *----------------------------------------------------------------------------*/
int32_t  Track_Get_Kp(void);
int32_t  Track_Get_Kd(void);
int32_t  Track_Get_StraightKp(void);
int32_t  Track_Get_StraightKd(void);
int16_t  Track_Get_SwitchThreshold(void);
int16_t  Track_Get_TransitionLow(void);
int16_t  Track_Get_TransitionHigh(void);
uint8_t  Track_Get_DFilterStrength(void);
bool     Track_Get_DCurveAdaptive(void);
uint8_t  Track_Get_CurveSpeedReduce(void);
uint8_t  Track_Get_NoiseThreshold(void);
bool     Track_Get_SharpTurnEnable(void);
int16_t  Track_Get_SharpZ(void);
uint8_t  Track_Get_SharpSpeedPct(void);
int16_t  Track_Get_SharpDetectThreshold(void);
bool     Track_Get_WideLineEnabled(void);
uint8_t  Track_Get_WideLineThreshold(void);
uint8_t  Track_Get_WideLineMinCount(void);
uint16_t Track_Get_WideLineMaskMs(void);
bool     Track_Get_YawLapEnabled(void);
float    Track_Get_YawLapThreshold(void);

/*----------------------------------------------------------------------------
 * 调试接口 (可通过 LCD / 串口读取)
 *----------------------------------------------------------------------------*/

/* 获取最近一次计算的线位置 (0~700, 中心=350) */
int16_t Track_Get_LinePosition(void);

/* 获取最近一次的位置误差 (正=线偏左) */
int16_t Track_Get_SteeringError(void);

/* 获取最近一次输出的 Z 值 (deg/s) */
int16_t Track_Get_SteeringZ(void);

/* 获取弯道降速后的实际速度 (mm/s) */
int16_t Track_Get_ActualSpeed(void);

/* 获取丢线计数器 (非0表示正在丢线, 单位 ms) */
uint16_t Track_Get_LostCounter(void);

/* 获取急转弯状态: 0=NORMAL 1=SHARP_TURN 2=SHARP_RECOVERY */
uint8_t Track_Get_SharpState(void);

#ifdef __cplusplus
}
#endif

#endif /* __TRACK_CONTROL_H__ */
