/*===========================================================================
 * IMU 精准转向模块 — 实现
 *
 * 弧线转弯: 边走边转 → 到位后直行保持航向
 *   电机: Motion_Car_Control(speed, -z)  →  V_x>0, V_z≠0
 *
 * 原地转弯: PID_Stop() + Motor_SetSpeed 直接驱动 → 左右轮反向等速 → 到位后停车
 *   PID 关闭后 PID_Tick 不干扰, IMU 独占电机
 *
 * 所有退出路径统一走 _turn_finish(), 确保停车 + 回调
 *===========================================================================*/

#include "imu_turn.h"
#include "imu_uart_driver.h"
#include "app_motor.h"
#include "bsp_motor_pwm.h"
#include <math.h>    /* fabsf */

/*===========================================================================
 * 内部常量
 *===========================================================================*/

#define Z_MAX               500

/* 模式 */
#define IMU_TURN_IDLE       0
#define IMU_TURN_ARC        1    /* 弧线转弯: 到位即结束                   */
#define IMU_TURN_SPOT       2    /* 原地转弯: 到位即结束                   */
#define IMU_TURN_ARC_LINE   3    /* 弧线+直行找线: TURNING → STRAIGHT → 找到线结束 */

/* 弧线子状态 */
#define ARC_TURNING         0    /* 转向段: 高 KP, 低速 */
#define ARC_STRAIGHT        1    /* 直行段: 低 KP, 死区 (仅 ARC_LINE 用) */

/*===========================================================================
 * 弧线转弯参数 (独立)
 *===========================================================================*/
static int16_t arc_kp_turn         = 200;
static int16_t arc_kp_straight     = 10;    /* 直行 KP 要低, 防震荡   */
static uint8_t arc_turn_spd_pct    = 25;
static uint8_t arc_straight_spd_pct = 100;
static float   arc_arrive_deg      = 5.0f;
static float   arc_deadband_deg    = 8.0f;  /* 死区放宽, 小偏差不修  */

/*===========================================================================
 * 黑线检测 (ARC_LINE 模式用)
 *===========================================================================*/
static uint8_t line_sensor_data[8];
static uint8_t line_threshold = 30;      /* 跟 track_control 噪声阈值一致 */
static bool    line_data_fresh = false;

/*===========================================================================
 * 原地转弯参数 (独立)
 *===========================================================================*/
static int16_t spot_kp             = 300;
static float   spot_arrive_deg     = 5.0f;   /* 到位阈值 (度)            */
static int16_t spot_min_z          = 20;     /* 最小角速度 (PWM)          */
static int     spot_arrive_cnt     = 0;      /* 连续到位计数             */
#define  SPOT_ARRIVE_TICKS         5        /* 连续N次在阈值内才算到位    */

/*===========================================================================
 * 内部状态
 *===========================================================================*/
static uint8_t  turn_mode          = IMU_TURN_IDLE;
static uint8_t  arc_sub_state      = ARC_TURNING;
static float    lock_yaw           = 0.0f;
static float    target_yaw         = 0.0f;
static bool     arrived            = false;    /* 弧线: 转向段是否到位 */
static int16_t  base_speed         = 0;        /* 弧线: 前进速度 mm/s  */
static int16_t  spot_max_z         = 0;        /* 原地: 最大角速度      */
static int8_t   spot_dir           = 0;        /* 原地: +1左转, -1右转  */

/* 完成通知 */
static IMU_Turn_DoneCallback done_cb   = NULL;
static bool     just_finished          = false;
static uint8_t  finish_reason          = 0;

/* 调试 */
static float   dbg_diff        = 0.0f;

/*===========================================================================
 * 内部辅助
 *===========================================================================*/

/* 角度归一化到 [-180, 180] */
static float _norm_angle(float deg)
{
    while (deg > 180.0f)  deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

/* 整数限幅 */
static int32_t _clamp_i32(int32_t v, int32_t lim)
{
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

/*===========================================================================
 * 统一退出 — 所有停止路径必须走这里
 *===========================================================================*/
static void _turn_finish(uint8_t reason)
{
    Motion_Stop();

    turn_mode       = IMU_TURN_IDLE;
    arc_sub_state   = ARC_TURNING;
    just_finished   = true;
    finish_reason   = reason;
    arrived         = false;
    lock_yaw        = 0.0f;
    target_yaw      = 0.0f;
    base_speed      = 0;
    spot_max_z      = 0;
    spot_dir        = 0;
    dbg_diff        = 0.0f;

    if (done_cb != NULL) {
        done_cb(reason);
    }
}

/*===========================================================================
 * 公共 API — 初始化 & 回调
 *===========================================================================*/

void IMU_Turn_Init(void)
{
    turn_mode       = IMU_TURN_IDLE;
    arc_sub_state   = ARC_TURNING;
    lock_yaw        = 0.0f;
    target_yaw      = 0.0f;
    arrived         = false;
    base_speed      = 0;
    spot_max_z      = 0;
    spot_dir        = 0;
    done_cb         = NULL;
    just_finished   = false;
    finish_reason   = 0;
    dbg_diff        = 0.0f;
}

void IMU_Turn_SetDoneCallback(IMU_Turn_DoneCallback cb)
{
    done_cb = cb;
}

/*===========================================================================
 * 公共 API — 启动
 *===========================================================================*/

bool IMU_Turn_StartArc(float angle_deg, int16_t speed)
{
    if (turn_mode != IMU_TURN_IDLE) return false;

    float euler[3];
    if (IMU_GetEuler(euler) != 0) return false;

    lock_yaw     = euler[2];
    target_yaw   = _norm_angle(lock_yaw + angle_deg);
    turn_mode    = IMU_TURN_ARC;
    arc_sub_state = ARC_TURNING;
    arrived      = false;
    base_speed   = speed;
    just_finished = false;

    return true;
}

bool IMU_Turn_StartSpot(float angle_deg, int16_t turn_speed)
{
    if (turn_mode != IMU_TURN_IDLE) return false;

    float euler[3];
    if (IMU_GetEuler(euler) != 0) return false;

    /* 关闭 PID, 防止 PID_Tick 干扰直接 PWM 控制 */
    PID_Stop();

    lock_yaw        = euler[2];
    target_yaw      = _norm_angle(lock_yaw + angle_deg);
    turn_mode       = IMU_TURN_SPOT;
    spot_max_z      = (turn_speed > 0) ? turn_speed : -turn_speed;
    spot_dir        = (angle_deg >= 0.0f) ? 1 : -1;
    spot_arrive_cnt = 0;
    just_finished   = false;

    return true;
}

bool IMU_Turn_StartArcUntilLine(float angle_deg, int16_t speed)
{
    if (turn_mode != IMU_TURN_IDLE) return false;

    float euler[3];
    if (IMU_GetEuler(euler) != 0) return false;

    lock_yaw        = euler[2];
    target_yaw      = _norm_angle(lock_yaw + angle_deg);
    turn_mode       = IMU_TURN_ARC_LINE;
    arc_sub_state   = ARC_TURNING;
    arrived         = false;
    base_speed      = speed;
    line_data_fresh = false;
    just_finished   = false;

    return true;
}

void IMU_Turn_FeedSensorData(const uint8_t data[8])
{
    for (int i = 0; i < 8; i++) line_sensor_data[i] = data[i];
    line_data_fresh = true;
}

void IMU_Turn_SetLineThreshold(uint8_t threshold)
    { line_threshold = threshold; }

/*===========================================================================
 * 公共 API — 停止 & 状态
 *===========================================================================*/

void IMU_Turn_Stop(void)
{
    if (turn_mode != IMU_TURN_IDLE) {
        _turn_finish(IMU_TURN_DONE_STOPPED);
    }
}

bool IMU_Turn_IsBusy(void)
{
    return (turn_mode != IMU_TURN_IDLE);
}

bool IMU_Turn_JustFinished(void)
{
    bool ret = just_finished;
    just_finished = false;
    return ret;
}

/*===========================================================================
 * 公共 API — 弧线参数
 *===========================================================================*/

void IMU_Turn_SetArcTurnGain(int16_t kp)          { arc_kp_turn = kp; }
void IMU_Turn_SetArcStraightGain(int16_t kp)       { arc_kp_straight = kp; }
void IMU_Turn_SetArcTurnSpeedPct(uint8_t pct)      { if (pct <= 100) arc_turn_spd_pct = pct; }
void IMU_Turn_SetArcStraightSpeedPct(uint8_t pct)  { if (pct <= 100) arc_straight_spd_pct = pct; }
void IMU_Turn_SetArcArriveThreshold(float deg)     { if (deg > 0.0f) arc_arrive_deg = deg; }
void IMU_Turn_SetArcDeadband(float deg)            { if (deg > 0.0f) arc_deadband_deg = deg; }

/*===========================================================================
 * 公共 API — 原地参数
 *===========================================================================*/

void IMU_Turn_SetSpotGain(int16_t kp)              { spot_kp = kp; }
void IMU_Turn_SetSpotArriveThreshold(float deg)     { if (deg > 0.0f) spot_arrive_deg = deg; }
void IMU_Turn_SetSpotSpeedMin(int16_t min_z)       { if (min_z >= 0) spot_min_z = min_z; }

/*===========================================================================
 * 公共 API — 调试
 *===========================================================================*/

float   IMU_Turn_GetTargetYaw(void)    { return target_yaw; }
float   IMU_Turn_GetCurrentDiff(void)  { return dbg_diff; }
bool    IMU_Turn_HasArrived(void)      { return arrived; }
uint8_t IMU_Turn_GetMode(void)         { return turn_mode; } /* 0=IDLE 1=ARC 2=SPOT 3=ARC_LINE */

/*===========================================================================
 * 核心 — 状态机驱动 (每 10ms 调用)
 *===========================================================================*/

void IMU_Turn_Tick(void)
{
    if (turn_mode == IMU_TURN_IDLE) return;

    /* ---- 读取 IMU ---- */
    float euler[3];
    if (IMU_GetEuler(euler) != 0) {
        /* IMU 离线 → 异常退出 */
        _turn_finish(IMU_TURN_DONE_IMU_OFF);
        return;
    }
    float cur_yaw = euler[2];

    /* 计算差值并归一化 */
    float diff = target_yaw - cur_yaw;
    diff = _norm_angle(diff);
    dbg_diff = diff;

    /* ==================================================================
     * 弧线转弯 (到位即结束)
     * ==================================================================*/
    if (turn_mode == IMU_TURN_ARC) {

        if (fabsf(diff) < arc_arrive_deg) {
            _turn_finish(IMU_TURN_DONE_ARRIVED);
            return;
        }

        int32_t z_raw = (int32_t)(diff * arc_kp_turn);
        z_raw = _clamp_i32(z_raw, Z_MAX);

        int16_t actual_speed = (int16_t)(((int32_t)base_speed * arc_turn_spd_pct) / 100);
        if (actual_speed < 0) actual_speed = 0;

        int32_t z_limit = ((int32_t)actual_speed * KX_Q20) / KZ_Q20;
        if (z_raw >  z_limit) z_raw =  z_limit;
        if (z_raw < -z_limit) z_raw = -z_limit;
        int16_t z = (int16_t)z_raw;

        Motion_Car_Control(actual_speed, -z);
        return;
    }

    /* ==================================================================
     * 弧线+直行找线 (到位后直行, 传感器看到黑线就退出)
     * ==================================================================*/
    if (turn_mode == IMU_TURN_ARC_LINE) {

        int32_t z_raw;
        int16_t z, actual_speed;

        if (arc_sub_state == ARC_TURNING) {

            /* 转向段: 还没到位, 继续转 */
            if (fabsf(diff) < arc_arrive_deg) {
                arc_sub_state = ARC_STRAIGHT;
                arrived       = true;
            }

            z_raw = (int32_t)(diff * arc_kp_turn);
            z_raw = _clamp_i32(z_raw, Z_MAX);

            actual_speed = (int16_t)(((int32_t)base_speed * arc_turn_spd_pct) / 100);
            if (actual_speed < 0) actual_speed = 0;

            int32_t z_limit = ((int32_t)actual_speed * KX_Q20) / KZ_Q20;
            if (z_raw >  z_limit) z_raw =  z_limit;
            if (z_raw < -z_limit) z_raw = -z_limit;
            z = (int16_t)z_raw;

            Motion_Car_Control(actual_speed, -z);
            return;
        }

        /* 直行段: 保持航向 + 检测黑线 */
        if (arc_sub_state == ARC_STRAIGHT) {

            /* 检查是否找到黑线 */
            if (line_data_fresh) {
                for (int i = 0; i < 8; i++) {
                    if (line_sensor_data[i] > line_threshold) {
                        _turn_finish(IMU_TURN_DONE_ARRIVED);
                        return;
                    }
                }
            }

            /* 先算速度, z_limit 要用 */
            actual_speed = (int16_t)(((int32_t)base_speed * arc_straight_spd_pct) / 100);
            if (actual_speed < 0) actual_speed = 0;

            /* 没找到线, 直行保持航向 */
            if (fabsf(diff) < arc_deadband_deg) {
                z = 0;
            } else {
                z_raw = (int32_t)(diff * arc_kp_straight);
                z_raw = _clamp_i32(z_raw, Z_MAX);

                int32_t z_limit = ((int32_t)actual_speed * KX_Q20) / KZ_Q20;
                if (z_raw >  z_limit) z_raw =  z_limit;
                if (z_raw < -z_limit) z_raw = -z_limit;
                z = (int16_t)z_raw;
            }

            Motion_Car_Control(actual_speed, -z);
            return;
        }
    }

    /* ==================================================================
     * 原地转弯 — 直接 PWM, 左右轮反向
     *   diff>0 左转: 左轮反转, 右轮正转
     *   diff<0 右转: 左轮正转, 右轮反转
     * ==================================================================*/
    if (turn_mode == IMU_TURN_SPOT) {

        /* 到位检测: 连续 N 次在阈值内才停车 (防一步跨过回不来) */
        if (fabsf(diff) < spot_arrive_deg) {
            spot_arrive_cnt++;
            if (spot_arrive_cnt >= SPOT_ARRIVE_TICKS) {
                _turn_finish(IMU_TURN_DONE_ARRIVED);
                return;
            }
            /* 已接近, 减速避免冲过头 */
            int16_t z_slow = spot_min_z / 2;
            Motor_SetSpeed(MOTOR_LEFT,  (diff >= 0.0f) ?  z_slow : -z_slow);
            Motor_SetSpeed(MOTOR_RIGHT, (diff >= 0.0f) ? -z_slow :  z_slow);
            return;
        }
        spot_arrive_cnt = 0;  /* 偏出去了, 重新计数 */

        /* z = kp × diff, 限幅到 spot_max_z */
        int32_t z_raw = (int32_t)(diff * spot_kp);
        int16_t z_abs = (int16_t)_clamp_i32(z_raw, spot_max_z);

        /* 最小角速度保护 */
        int16_t abs_z = (z_abs >= 0) ? z_abs : -z_abs;
        if (abs_z < spot_min_z) {
            z_abs = spot_min_z;
        }

        /* 方向: diff>0 → 需要左转 → 左轮正转 右轮反转 */
        int16_t z = (diff >= 0.0f) ? z_abs : -z_abs;

        /* 绕过 PID, 直接驱动 H 桥: speed>0=正转, speed<0=反转 */
        Motor_SetSpeed(MOTOR_LEFT,   z);   /* z>0正转, z<0反转 */
        Motor_SetSpeed(MOTOR_RIGHT, -z);   /* z>0反转, z<0正转 */
        return;
    }
}
