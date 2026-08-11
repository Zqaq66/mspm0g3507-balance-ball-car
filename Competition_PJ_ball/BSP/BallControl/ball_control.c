/**
 * @file  ball_control.c
 * @brief 球杆平衡控制模块 — 方向分段 PD + 加速度前馈
 *
 * 电机控制: Emm_V5_Pos_Control 绝对位置模式, 每条命令自含方向+raF.
 *           不依赖 Set_QPos_Params 预置参数.
 */

#include "ball_control.h"
#include "emm_v5.h"

/*===========================================================================
 * 内部辅助
 *===========================================================================*/

#define CLAMP(val, lo, hi)  do { \
    if ((val) < (lo)) (val) = (lo); \
    if ((val) > (hi)) (val) = (hi); \
} while(0)

/** 发送绝对位置命令 (正脉冲=CW, 负脉冲=CCW) */
static void BallControl_SendMotorPosition(int32_t pulses)
{
    uint8_t  dir;
    uint32_t clk;

    if (pulses >= 0) {
        dir = 0;
        clk = (uint32_t)pulses;
    } else {
        dir = 1;
        clk = (uint32_t)(-pulses);
    }

    Emm_V5_Pos_Control(BALL_MOTOR_ADDR, dir,
                       BALL_MOTOR_VEL_RPM,
                       BALL_MOTOR_ACC,
                       clk,
                       1,   /* raF = 绝对位置 */
                       0);
}

/*===========================================================================
 * 静态状态
 *===========================================================================*/

static int16_t kp_fixed_q10, kd_fixed_q10;
static int16_t kp_lift_q10,  kd_lift_q10;
static int16_t ki_q10;
static int16_t deadband_mm;
static int16_t kff_pulses_per_10mg;

static int16_t active_kp_q10, active_kd_q10;
static int8_t  active_direction;

static int32_t integral_Q20;
static int16_t last_offset_mm;
static int16_t filtered_velocity;
static int16_t filtered_accel;
static int32_t target_pulses;
static uint8_t  first_frame;
static uint8_t  control_enabled;

static BallState_t state;

/*===========================================================================
 * 初始化
 *===========================================================================*/

void BallControl_Init(void)
{
    kp_fixed_q10 = BALL_DEFAULT_KP_FIXED_Q10;
    kd_fixed_q10 = BALL_DEFAULT_KD_FIXED_Q10;
    kp_lift_q10  = BALL_DEFAULT_KP_LIFT_Q10;
    kd_lift_q10  = BALL_DEFAULT_KD_LIFT_Q10;
    ki_q10       = BALL_DEFAULT_KI_Q10;
    deadband_mm  = BALL_DIRECTION_DEADBAND_MM;
    kff_pulses_per_10mg = BALL_KFF_PULSES_PER_10MG;

    active_kp_q10  = kp_fixed_q10;
    active_kd_q10  = kd_fixed_q10;
    active_direction = 0;

    integral_Q20       = 0;
    last_offset_mm     = 0;
    filtered_velocity  = 0;
    filtered_accel     = 0;
    target_pulses      = 0;
    first_frame        = 1;
    control_enabled    = 0;

    state.offset_mm          = 0;
    state.velocity_mm_s      = 0;
    state.target_pulses      = 0;
    state.accel_10mg         = 0;
    state.feedback_pulses    = 0;
    state.feedforward_pulses = 0;
    state.active_dir         = 0;
    state.enabled            = 0;
    state.ball_lost          = 0;
    state.frame_counter      = 0;
}

/*===========================================================================
 * 启停
 *===========================================================================*/

void BallControl_Enable(uint8_t enable)
{
    if (enable) {
        Emm_V5_Stop_Now(BALL_MOTOR_ADDR, 0);
        Emm_V5_En_Control(BALL_MOTOR_ADDR, 1, 0);
        Emm_V5_Reset_CurPos_To_Zero(BALL_MOTOR_ADDR);

        integral_Q20       = 0;
        filtered_velocity  = 0;
        filtered_accel     = 0;
        last_offset_mm     = 0;
        first_frame        = 1;
        active_direction   = 0;
        target_pulses      = 0;
    } else {
        Emm_V5_Stop_Now(BALL_MOTOR_ADDR, 0);
        Emm_V5_En_Control(BALL_MOTOR_ADDR, 0, 0);
        target_pulses = 0;
    }

    control_enabled = enable;
    state.enabled   = enable;
}

uint8_t BallControl_IsEnabled(void)
{
    return control_enabled;
}

void BallControl_ZeroMotor(void)
{
    Emm_V5_Stop_Now(BALL_MOTOR_ADDR, 0);
    Emm_V5_Reset_CurPos_To_Zero(BALL_MOTOR_ADDR);
    target_pulses = 0;
}

/*===========================================================================
 * 参数设置
 *===========================================================================*/

void BallControl_SetDirectionalPID(int16_t kp_fix_q10, int16_t kd_fix_q10,
                                    int16_t kp_lft_q10, int16_t kd_lft_q10,
                                    int16_t ki_q10_val, int16_t db_mm)
{
    if (kp_fix_q10 > 0) kp_fixed_q10 = kp_fix_q10;
    if (kd_fix_q10 > 0) kd_fixed_q10 = kd_fix_q10;
    if (kp_lft_q10 > 0) kp_lift_q10  = kp_lft_q10;
    if (kd_lft_q10 > 0) kd_lift_q10  = kd_lft_q10;
    if (ki_q10_val >= 0) ki_q10 = ki_q10_val;
    if (db_mm     >= 0) deadband_mm = db_mm;
}

void BallControl_SetFeedforward(int16_t pulses_per_10mg)
{
    kff_pulses_per_10mg = pulses_per_10mg;
}

/*===========================================================================
 * 反馈更新 (K230 新帧时调用)
 *===========================================================================*/

void BallControl_UpdateFeedback(int16_t offset_mm, uint32_t dt_ms)
{
    int32_t p_term, d_term, i_term, fb;
    int16_t error, velocity;

    if (first_frame) {
        last_offset_mm = offset_mm;
        first_frame = 0;
        return;
    }

    state.offset_mm = offset_mm;
    state.frame_counter++;

    /* 速度 + 滤波 */
    if (dt_ms > 0 && dt_ms < 500) {
        velocity = (int16_t)(((int32_t)(offset_mm - last_offset_mm) * 1000)
                             / (int32_t)dt_ms);
        filtered_velocity = (BALL_VEL_FILTER_OLD_WEIGHT * filtered_velocity
                           + BALL_VEL_FILTER_NEW_WEIGHT * velocity) / 10;
    }
    last_offset_mm = offset_mm;
    state.velocity_mm_s = filtered_velocity;

    /* 方向切换 */
    if (offset_mm > deadband_mm) {
        active_kp_q10 = kp_lift_q10;
        active_kd_q10 = kd_lift_q10;
        active_direction = -1;
    } else if (offset_mm < -deadband_mm) {
        active_kp_q10 = kp_fixed_q10;
        active_kd_q10 = kd_fixed_q10;
        active_direction = 1;
    }
    state.active_dir = (active_direction > 0) ? 0 : 1;

    /* PD — 误差输入限幅: 不管球多远, 控制器最多"看到"±MAX_ERROR_MM */
    {
    int16_t clamped = offset_mm;
    CLAMP(clamped, -BALL_MAX_ERROR_MM, BALL_MAX_ERROR_MM);
    error = -clamped;
    }
    p_term = ((int32_t)active_kp_q10 * error) >> 10;
    /* 平方阻尼: v×|v| 保留方向, v=0附近不动, v大时猛刹 */
    {
    int32_t v = filtered_velocity;
    int32_t v_abs = v >= 0 ? v : -v;
    d_term = ((int32_t)active_kd_q10 * v * v_abs) >> 17;
    }

    /* 积分 */
    integral_Q20 += (int32_t)ki_q10 * error * (int32_t)dt_ms;
    CLAMP(integral_Q20,
          -(int32_t)BALL_INTEGRAL_LIMIT_Q10 * 1000,
           (int32_t)BALL_INTEGRAL_LIMIT_Q10 * 1000);
    i_term = integral_Q20 >> 20;

    fb = p_term + i_term - d_term;
    state.feedback_pulses = (int16_t)fb;

    /* 合成 */
    target_pulses = fb + state.feedforward_pulses;
    CLAMP(target_pulses, -BALL_MAX_PULSES, BALL_MAX_PULSES);
    state.target_pulses = target_pulses;
}

/*===========================================================================
 * 前馈更新 (每 10ms 独立调用)
 *===========================================================================*/

void BallControl_UpdateFeedforward(int16_t accel_y_mg)
{
    int32_t ff;

    filtered_accel = (BALL_ACCEL_FILTER_OLD_WEIGHT * filtered_accel
                    + BALL_ACCEL_FILTER_NEW_WEIGHT * accel_y_mg) / 10;
    state.accel_10mg = (int16_t)(filtered_accel / 100);

    ff = (int32_t)filtered_accel * kff_pulses_per_10mg / 100;
    CLAMP(ff, -BALL_FF_PULSE_LIMIT, BALL_FF_PULSE_LIMIT);
    state.feedforward_pulses = (int16_t)ff;

    target_pulses = state.feedback_pulses + ff;
    CLAMP(target_pulses, -BALL_MAX_PULSES, BALL_MAX_PULSES);
    state.target_pulses = target_pulses;
}

/*===========================================================================
 * 获取控制输出
 *===========================================================================*/

int32_t BallControl_GetOutput(void)
{
    return target_pulses;
}

void BallControl_SendCommand(void)
{
    BallControl_SendMotorPosition(target_pulses);
}

const BallState_t* BallControl_GetState(void)
{
    return &state;
}
