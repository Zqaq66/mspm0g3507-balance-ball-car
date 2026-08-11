/**
 * @file  ball_control.h
 * @brief 球杆平衡控制模块 —— 公共接口与参数定义
 *
 * 控制架构: 方向分段 PD + 加速度前馈 + 速度反馈
 * 适用机构: 单端铰链 + 曲柄连杆 (正反传动比不对称)
 * 数值格式: Q5.10 定点数 (适配 MSPM0G3507 无 FPU)
 *
 * 依赖:
 *   BSP/Camera/camera_uart.h   -- K230 视觉 (offset_mm)
 *   BSP/IMU/imu_uart_driver.h  -- YbIMU 加速度 (前馈)
 *   BSP/Stepper/emm_v5.h       -- Emm_V5 步进电机
 */

#ifndef BALL_CONTROL_H
#define BALL_CONTROL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================
 * 电机参数 (与驱动器配置一致)
 *===========================================================================*/

/** 电机地址 */
#define BALL_MOTOR_ADDR                 1U

/** QPos 模式: 转速 RPM、加速度 */
#define BALL_MOTOR_VEL_RPM              300U
#define BALL_MOTOR_ACC                  20U

/** 绝对位置参考: raF=1 */
#define BALL_MOTOR_RAF                  1U

/** 1.8度电机 + 32细分 → 200×32/360 = 17.778 脉冲/度
 *  Q10: 18204 ≈ 17.778 × 1024 */
#define BALL_PULSES_PER_DEGREE_Q10      18204

/** 绝对位置限幅: ±30度 → 533脉冲 */
#define BALL_MAX_PULSES                 533

/*===========================================================================
 * 默认 PID 参数 (Q5.10 格式, diansai MATLAB 优化结果)
 *
 * 转换为 Q5.10: value_Q10 = (int16_t)(float_value * 1024 + 0.5f)
 *
 * 固定端参数 (小球靠近固定铰链, K230 offset_mm > 0):
 *   Kp=1.890 → 1935,  Kd=1.402 → 1436
 * 升降端参数 (小球靠近升降装置, K230 offset_mm < 0):
 *   Kp=1.932 → 1978,  Kd=1.366 → 1399
 *===========================================================================*/

#define BALL_DEFAULT_KP_FIXED_Q10       1024*1.4   //3.517     //1.40   /* 1.890 */     //1.4
#define BALL_DEFAULT_KD_FIXED_Q10       1024*0.8   //1.1       //1.4      /* 1.402 */   //1.2
											        
#define BALL_DEFAULT_KP_LIFT_Q10        1024*1.32  //1.805     //1.32   /* 1.932 */		//1.32
#define BALL_DEFAULT_KD_LIFT_Q10        1024*1     //0.7       //1.25       /* 1.366 */	//1.2              //合页段->移动端刹车力度
											       
#define BALL_DEFAULT_KI_Q10             1024*1     //0         //0.3    /* 0.200 */     //0.2

/** 方向切换死区 (mm), 防边界抖动 */
#define BALL_DIRECTION_DEADBAND_MM      1

/** 误差输入限幅 (mm): 控制器最多"看到"±20mm误差,
 *  超过部分被截断, 防止大误差时P项过大导致发散 */
#define BALL_MAX_ERROR_MM               20

/*===========================================================================
 * 前馈参数
 *
 * Kff = 57.2958 / 零位传动比 × 脉冲/度
 *     = 57.2958 / 0.19558 × 17.778 ≈ 5208 pulse/g
 *
 * Q10 会溢出(>32767), 因此存储"pulse per 10mg", 前馈时两步转换:
 *   accel_10mg = accel_g × 100  →  pulses = accel_10mg × 52 / 10
 *   等价于: pulses = accel_g × 5208 (整数乘法)
 *===========================================================================*/

/** 每 m/s^2 加速度对应的脉冲数 × 100 (即每 0.01g = 52 脉冲) */
#define BALL_KFF_PULSES_PER_10MG        52

/*===========================================================================
 * 滤波参数
 *===========================================================================*/

/** 速度一阶滤波: α = 0.7 → 新值权重 = 3/10 */
#define BALL_VEL_FILTER_NEW_WEIGHT      4
#define BALL_VEL_FILTER_OLD_WEIGHT      6

/** 加速度滤波: α = 0.8 → 新值权重 = 2/10 */
#define BALL_ACCEL_FILTER_NEW_WEIGHT    2
#define BALL_ACCEL_FILTER_OLD_WEIGHT    8

/** K230 超时 (ms), 超时后关位置反馈, 保前馈 */
#define BALL_K230_TIMEOUT_MS            150U

/** 电机命令最短间隔 (ms), 等于控制周期 */
#define BALL_MOTOR_CMD_INTERVAL_MS      10U

/** 积分限幅 (Q5.10) */
#define BALL_INTEGRAL_LIMIT_Q10         1024*80   /* 10.0 × 1024 */

/** 加速度前馈输出限幅 (脉冲), 防前馈过大导致超限 */
#define BALL_FF_PULSE_LIMIT             60

/*===========================================================================
 * 调试状态结构体 (供 LCD 显示 / Watch 窗口)
 *===========================================================================*/

typedef struct {
    int16_t offset_mm;           /**< 当前 K230 偏移 (mm) */
    int16_t velocity_mm_s;       /**< 滤波后速度 (mm/s) */
    int32_t target_pulses;       /**< 输出脉冲数 */
    int16_t accel_10mg;          /**< Y轴加速度 (10mg 单位) */
    int16_t feedback_pulses;     /**< PD 反馈部分 */
    int16_t feedforward_pulses;  /**< 前馈部分 */
    uint8_t active_dir;          /**< 0=固定端参数, 1=升降端参数 */
    uint8_t enabled;             /**< 闭环使能 */
    uint8_t ball_lost;           /**< 球丢失 */
    uint32_t frame_counter;      /**< 累计有效帧数 */
} BallState_t;

/*===========================================================================
 * 公共 API
 *===========================================================================*/

/** 初始化控制状态, 电机保持失能 */
void BallControl_Init(void);

/** 启动/停止闭环控制
 *  @param enable 1=启动(使能电机+清积分), 0=停止(急停+失能) */
void BallControl_Enable(uint8_t enable);

/** 获取使能状态 */
uint8_t BallControl_IsEnabled(void);

/** 将电机当前位置设为绝对零点 */
void BallControl_ZeroMotor(void);

/** 设置方向分段 PD 参数 (全部 Q5.10)
 *  @param deadband_mm 方向切换死区 (0~10) */
void BallControl_SetDirectionalPID(int16_t kp_fix_q10, int16_t kd_fix_q10,
                                    int16_t kp_lft_q10, int16_t kd_lft_q10,
                                    int16_t ki_q10, int16_t deadband_mm);

/** 设置加速度前馈系数 (Q格式: pulses_per_10mg, 例: 52 = 5.2 pulse/mg) */
void BallControl_SetFeedforward(int16_t pulses_per_10mg);

/**
 * @brief 位置反馈更新 — K230 新帧到达时调用 (~30-60Hz)
 *
 * 更新速度估计、积分累积、PD 输出。
 * 重复调用会导致速度=0，必须在 offset 变化时调用。
 *
 * @param offset_mm  K230 偏移 (mm), 范围 ±125
 * @param dt_ms      距上次调用时间 (ms)
 */
void BallControl_UpdateFeedback(int16_t offset_mm, uint32_t dt_ms);

/**
 * @brief 加速度前馈更新 — 每 10ms 独立调用 (100Hz)
 *
 * 与 K230 帧率解耦，小车加速时即时响应。
 *
 * @param accel_y_mg  YbIMU Y轴加速度 (毫 g), 已减零偏
 */
void BallControl_UpdateFeedforward(int16_t accel_y_mg);

/**
 * @brief 获取当前控制输出 (反馈+前馈合成结果)
 * @return 目标脉冲数
 */
int32_t BallControl_GetOutput(void);

/** 发送当前输出到电机 (Pos_Control 绝对位置模式, 每条自含 raF=1) */
void BallControl_SendCommand(void);

/** 获取调试状态快照 */
const BallState_t* BallControl_GetState(void);

#ifdef __cplusplus
}
#endif

#endif /* BALL_CONTROL_H */
