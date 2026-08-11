/*===========================================================================
 * 八路灰度传感器巡线控制 — 实现
 *
 * 控制流水线:
 *   data[8]
 *     │
 *     ├─ [模式匹配] 检测直角弯: 一侧连续≥3个传感器超阈值
 *     │     左直角: [高,高,高, 0,0,0,0,0] → SHARP_TURN 左转
 *     │     右直角: [0,0,0,0,0, 高,高,高] → SHARP_TURN 右转
 *     │
 *     ├─ [位置检测] 平方加权质心 → pos (0~700)
 *     │
 *     ├─ [丢线判断] 直角弯盲转(1s) vs 普通丢线→直接停车
 *     │
 *     ├─ [转向控制] 急转: 固定Z / 普通: PD
 *     │
 *     └─ [执行] Motion_Car_Control(speed, -z)
 *===========================================================================*/

#include "track_control.h"
#include "app_motor.h"
#include "imu_uart_driver.h"
#include "timer.h"
#include <stdbool.h>

/*===========================================================================
 * 普通巡线参数
 *===========================================================================*/
static int32_t steering_kp = 425;
static int32_t steering_kd = 500;
static uint8_t noise_threshold   = 30;
static uint8_t curve_speed_reduce = 50;

/* 增益调度: 直线段用软增益抑制振荡, 弯道段用激进增益跟踪曲率 */
static int32_t straight_kp           = 200;
static int32_t straight_kd           = 500;
static int16_t gain_switch_threshold = 80;

/* D 项低通滤波: 一阶 IIR, 平滑传感器帧间抖动 */
static uint8_t d_filter_strength = 3;
static int16_t filtered_delta    = 0;

/* 增益过渡带: 三区线性插值替代硬阈值切换 */
static int16_t transition_low    = 40;
static int16_t transition_high   = 160;
static bool    d_curve_adaptive  = true;  /* 弯道区自动降D滤波强度 */

#define CENTER_POS          350
#define Z_MAX               500
#define Q_SCALE             1024

/*===========================================================================
 * 直角弯特判参数
 *===========================================================================*/
static bool    sharp_enabled          = true;
static int16_t sharp_detect_threshold = 100;  /* 连续超过此值 → 直角弯     */
static int16_t sharp_z                = 250;  /* 急转弯固定 Z (deg/s)       */
static uint8_t sharp_speed_pct        = 30;   /* 急转弯速度百分比            */
static int16_t sharp_exit_error       = 100;  /* |error|<此值 → 退出急转     */

#define SHARP_DETECT_COUNT   3               /* 连续N个传感器超阈值=直角弯  */
#define SHARP_LOST_TIMEOUT_MS 1000           /* 急转丢线超时                 */
#define SHARP_MIN_TURN_MS     100           /* 最短急转时长, 防过早退出     */

/* 宽线检测停车 */
static bool    wide_line_enabled   = true;
static uint8_t wide_line_threshold = 80;    /* 传感器值超过此值 → "看到线" */
static uint8_t wide_line_min_count = 3;     /* 至少这么多传感器看到线 → 触发 */
static uint16_t wide_line_mask_ms  = 2000;     /* 启动后屏蔽宽线时间(ms), 0=不屏蔽 */
static uint32_t wide_line_start_ms = 0;     /* 屏蔽起始时刻 */

/* Yaw 一周停车 */
static bool  yaw_lap_enabled     = false;
static float yaw_lap_threshold   = 355.0f; /* 累积阈值 (度) */
static bool  yaw_tracking        = false;  /* 是否正在追踪中 */
static float yaw_accumulated     = 0.0f;   /* 已累积角度 */
static float yaw_prev            = 0.0f;   /* 上一帧 yaw */
static bool  yaw_prev_valid      = false;  /* yaw_prev 是否有效 */

/*----------------------------------------------------------------------------
 * 急转弯状态
 *----------------------------------------------------------------------------*/
#define SHARP_NORMAL     0
#define SHARP_TURN       1    /* 急转中 (线可见) */
#define SHARP_RECOVERY   2    /* 盲转中 (丢线)   */

/*===========================================================================
 * 内部状态
 *===========================================================================*/
static int16_t  last_error       = 0;
static int16_t  last_z           = 0;

static uint8_t  sharp_state      = SHARP_NORMAL;
static int16_t  sharp_direction  = 0;    /* +1=左转 -1=右转 */
static uint32_t sharp_lost_ms    = 0;
static uint32_t sharp_start_ms   = 0;    /* 急转开始时刻 (最短时长用) */

/* 停车回调 */
static Track_StopCallback track_stop_cb = NULL;
static bool     already_stopped = false;   /* 防重复触发 */

static int16_t  dbg_position  = 0;
static int16_t  dbg_error     = 0;
static int16_t  dbg_z         = 0;
static int16_t  dbg_speed     = 0;
static uint16_t dbg_lost_ms   = 0;
static uint8_t  dbg_sharp_st  = 0;

/*===========================================================================
 * 直角弯模式匹配
 *===========================================================================*/

/* 从左侧 (index 0) 向内数连续超过阈值的传感器个数 */
static int count_left_edge(uint8_t data[8])
{
    int cnt = 0;
    for (int i = 0; i < 8; i++) {
        if (data[i] > sharp_detect_threshold) cnt++;
        else break;
    }
    return cnt;
}

/* 从右侧 (index 7) 向内数连续超过阈值的传感器个数 */
static int count_right_edge(uint8_t data[8])
{
    int cnt = 0;
    for (int i = 7; i >= 0; i--) {
        if (data[i] > sharp_detect_threshold) cnt++;
        else break;
    }
    return cnt;
}

/*===========================================================================
 * 公共 API
 *===========================================================================*/

void Track_Control_Init(void)
{
    /* 注意: 不清 already_stopped, 等真的找回线再清 */
    last_error      = 0;
    last_z          = 0;
    sharp_state     = SHARP_NORMAL;
    sharp_direction = 0;
    sharp_lost_ms   = 0;
    sharp_start_ms   = 0;
    dbg_position    = 0;
    dbg_error       = 0;
    dbg_z           = 0;
    dbg_speed       = 0;
    dbg_lost_ms     = 0;
    dbg_sharp_st    = 0;
    filtered_delta  = 0;
    yaw_tracking    = false;
    yaw_accumulated = 0.0f;
    yaw_prev_valid  = false;
}

void Track_SetSteeringGains(int32_t kp, int32_t kd)
    { steering_kp = kp; steering_kd = kd; }

void Track_SetCurveSpeedReduce(uint8_t pct)
    { if (pct <= 100) curve_speed_reduce = pct; }

void Track_SetStraightGains(int32_t kp, int32_t kd)
    { straight_kp = kp; straight_kd = kd; }

void Track_SetGainSwitchThreshold(int16_t threshold)
{
    if (threshold > 0 && threshold <= 350) {
        gain_switch_threshold = threshold;
        /* 自动派生过渡带: low = T/2, high = T*3/2 */
        transition_low  = threshold / 2;
        transition_high = threshold + transition_low;
        if (transition_high > 350) transition_high = 350;
    }
}

void Track_SetGainTransitionBand(int16_t low, int16_t high)
{
    if (low < 0)   low = 0;
    if (high > 350) high = 350;
    if (low > high) { int16_t tmp = low; low = high; high = tmp; }
    transition_low  = low;
    transition_high = high;
    gain_switch_threshold = (int16_t)(((int32_t)low + (int32_t)high) / 2);
}

void Track_SetDCurveAdaptive(bool enable)
    { d_curve_adaptive = enable; }

void Track_SetDFilterStrength(uint8_t strength)
    { if (strength <= 8) d_filter_strength = strength; }

void Track_SetNoiseThreshold(uint8_t th)
    { noise_threshold = th; }

void Track_SetSharpTurnEnable(bool en)
    { sharp_enabled = en; if (!en) sharp_state = SHARP_NORMAL; }

void Track_SetSharpTurnParams(int16_t entry_err, int16_t active_err,
                              int16_t exit_err, int16_t sz, uint8_t spd)
{
    /* entry_err / active_err 在本版本中不再使用 (模式匹配取代了误差检测)
     * 保留 API 签名兼容, 只更新实际用到的参数 */
    (void)entry_err;
    (void)active_err;
    sharp_exit_error = exit_err;
    sharp_z          = sz;
    if (spd <= 100) sharp_speed_pct = spd;
}

/* 设置直角弯检测阈值 (连续超过此值的传感器数 >=3 判定为直角弯) */
void Track_SetSharpDetectThreshold(int16_t th)
    { sharp_detect_threshold = th; }

void Track_SetWideLineStopEnable(bool enable)
    { wide_line_enabled = enable; }

void Track_SetWideLineParams(uint8_t threshold, uint8_t min_count)
{
    wide_line_threshold = threshold;
    if (min_count <= 8) wide_line_min_count = min_count;
}

void Track_SetWideLineMaskMs(uint16_t ms)
{
    wide_line_mask_ms  = ms;
    wide_line_start_ms = Get_Time();  /* 从此刻开始计时 */
}

void Track_SetYawLapStopEnable(bool enable)
    { yaw_lap_enabled = enable; if (!enable) yaw_tracking = false; }

void Track_SetYawLapThreshold(float degrees)
    { if (degrees > 0.0f && degrees <= 720.0f) yaw_lap_threshold = degrees; }

void Track_SetStopCallback(Track_StopCallback cb)
    { track_stop_cb = cb; }

static void _do_stop(uint8_t reason)
{
    if (already_stopped) {
        return;  /* 已经停过了, 不重复触发回调 */
    }
    already_stopped = true;

    Motion_Stop();
    last_error      = 0;
    last_z          = 0;
    sharp_state     = SHARP_NORMAL;
    sharp_direction = 0;
    sharp_lost_ms   = 0;
    sharp_start_ms  = 0;
    dbg_z           = 0;
    dbg_speed       = 0;
    dbg_lost_ms     = 0;
    dbg_sharp_st    = 0;

    if (track_stop_cb != NULL) {
        track_stop_cb(reason);
    }
}

void Track_Control_Stop(void)
{
    _do_stop(TRACK_STOP_MANUAL);
}

/*===========================================================================
 * Yaw 一周停车
 *===========================================================================*/

void Track_StartYawTracking(void)
{
    float euler[3];
    if (IMU_GetEuler(euler) == 0) {
        yaw_accumulated = 0.0f;
        yaw_prev        = euler[2];
        yaw_prev_valid  = true;
        yaw_tracking    = true;
    }
}

void Track_Yaw_Tick(void)
{
    if (!yaw_tracking) return;

    float euler[3];
    if (IMU_GetEuler(euler) != 0) return;

    float cur_yaw = euler[2];
    if (yaw_prev_valid && cur_yaw != yaw_prev) {
        float delta = cur_yaw - yaw_prev;
        if (delta > 180.0f)       delta -= 360.0f;
        else if (delta < -180.0f) delta += 360.0f;
        yaw_accumulated += (delta < 0.0f) ? -delta : delta;

        if (yaw_accumulated >= yaw_lap_threshold) {
            _do_stop(TRACK_STOP_YAW_LAP);
        }
    }
    yaw_prev = cur_yaw;
}

/*===========================================================================
 * 只巡直线模式
 *===========================================================================*/

enum { SM_IDLE, SM_ACCEL, SM_CRUISE, SM_DECEL, SM_STOPPED };

static bool    sm_active     = false;
static uint8_t sm_state      = SM_IDLE;
static int16_t sm_cur_speed  = 0;
static uint8_t sm_curve_cnt  = 0;
static float   sm_start_yaw  = 0.0f;  /* 进入CRUISE时的yaw */

/* 弯道检测模式: 0=Track传感器|error|, 1=陀螺仪yaw偏移 */
static uint8_t sm_detect_mode        = 1;
static bool    sm_monotonic          = false;   /* 单调递增检查 */
static int16_t sm_last_detect_val    = 0;      /* 上一次检测值 */

/* 参数 (全部独立, 不与其他模式共用) */
static int16_t sm_target_speed       = 250;    /* 巡航速度 mm/s */
static int16_t sm_accel_step         = 2;      /* 每10ms加速增量 */
static int16_t sm_decel_step         = 2;      /* 每10ms减速减量 */
static int16_t sm_max_accel_mmss     = 1470;   /* 0.15g ≈ 1470 mm/s² */
static int16_t sm_curve_err_thresh   = 50;     /* Track模式: |error|阈值 */
static uint8_t sm_curve_confirm      = 8;      /* Track模式: 连续确认tick数 */
static float   sm_gyro_angle_thresh  = 5.0f;  /* Gyro模式: yaw偏移阈值(度) */
static uint8_t sm_gyro_angle_confirm = 3;      /* Gyro模式: 连续确认tick数 */

/*----------------------------------------------------------------------------*/
void StraightMode_Init(void) { sm_active = false; sm_state = SM_IDLE; }

void StraightMode_Start(void)
{
    sm_active    = true;
    sm_state     = SM_ACCEL;
    sm_cur_speed = 0;
    sm_curve_cnt = 0;
}

void StraightMode_Stop(void)
{
    sm_active = false;
    sm_state  = SM_IDLE;
    sm_cur_speed = 0;
    Motion_Stop();
    PID_Stop();
}

bool StraightMode_IsActive(void)    { return sm_active; }
int16_t StraightMode_GetSpeed(void) { return sm_cur_speed; }

void StraightMode_Tick(void)
{
    if (!sm_active || sm_state == SM_STOPPED) return;

    /* 读 IMU X 轴加速度 */
    float accel[3];
    IMU_GetAccelerometer(accel);
    int16_t ax_mmss = (int16_t)(accel[0] * 9800.0f);
    if (ax_mmss < 0) ax_mmss = -ax_mmss;   /* 只看大小 */

    switch (sm_state) {
    case SM_ACCEL:
        if (ax_mmss < sm_max_accel_mmss)
            sm_cur_speed += sm_accel_step;
        if (sm_cur_speed >= sm_target_speed) {
            sm_cur_speed = sm_target_speed;
            sm_state     = SM_CRUISE;
            sm_curve_cnt = 0;
            sm_last_detect_val = 0;
            /* 进入巡航时记录起始yaw (陀螺仪模式用) */
            float euler[3];
            if (IMU_GetEuler(euler) == 0)
                sm_start_yaw = euler[2];
        }
        break;
    case SM_CRUISE:
        sm_cur_speed = sm_target_speed;
        /* 陀螺仪模式: 监测yaw偏移 */
        if (sm_detect_mode == 1) {
            float euler[3];
            if (IMU_GetEuler(euler) == 0) {
                float diff = euler[2] - sm_start_yaw;
                if (diff > 180.0f)       diff -= 360.0f;
                else if (diff < -180.0f) diff += 360.0f;
                if (diff < 0.0f) diff = -diff;
                int16_t val = (int16_t)(diff * 10.0f);  /* 0.1°精度 */
                if (diff > sm_gyro_angle_thresh) {
                    if (sm_monotonic && val < sm_last_detect_val)
                        sm_curve_cnt = 0;
                    sm_curve_cnt++;
                } else {
                    sm_curve_cnt = 0;
                }
                sm_last_detect_val = val;
                if (sm_curve_cnt >= sm_gyro_angle_confirm)
                    sm_state = SM_DECEL;
            }
        }
        break;
    case SM_DECEL:
        sm_cur_speed -= sm_decel_step;
        if (sm_cur_speed <= 0) {
            sm_cur_speed = 0;
            sm_state     = SM_STOPPED;
            _do_stop(TRACK_STOP_STRAIGHT_MODE);
        }
        break;
    }
}

void StraightMode_FeedError(int16_t abs_error)
{
    if (sm_detect_mode != 0) return;                /* 非Track模式不处理 */
    if (sm_state != SM_CRUISE) { sm_curve_cnt = 0; return; }
    if (abs_error > sm_curve_err_thresh) {
        /* 单调检查: 值回落则重置计数, 过滤振荡误触发 */
        if (sm_monotonic && abs_error < sm_last_detect_val)
            sm_curve_cnt = 0;
        sm_curve_cnt++;
    } else {
        sm_curve_cnt = 0;
    }
    sm_last_detect_val = abs_error;
    if (sm_curve_cnt >= sm_curve_confirm)
        sm_state = SM_DECEL;
}

/* 参数设置 */
void StraightMode_SetTargetSpeed(int16_t v)             { if (v > 0) sm_target_speed = v; }
void StraightMode_SetAccelStep(int16_t s)                { if (s > 0) sm_accel_step = s; }
void StraightMode_SetDecelStep(int16_t s)                { if (s > 0) sm_decel_step = s; }
void StraightMode_SetMaxAccel(float g)                   { if (g > 0.0f) sm_max_accel_mmss = (int16_t)(g * 9800.0f); }
void StraightMode_SetCurveDetectMode(uint8_t mode)       { if (mode <= 1) sm_detect_mode = mode; }
void StraightMode_SetCurveErrorThreshold(int16_t e)      { if (e > 0) sm_curve_err_thresh = e; }
void StraightMode_SetCurveConfirmTicks(uint8_t n)        { if (n > 0 && n <= 50) sm_curve_confirm = n; }
void StraightMode_SetGyroAngleThreshold(float degrees)   { if (degrees > 0.0f) sm_gyro_angle_thresh = degrees; }
void StraightMode_SetGyroAngleConfirmTicks(uint8_t n)    { if (n > 0 && n <= 50) sm_gyro_angle_confirm = n; }
void StraightMode_SetMonotonicCheck(bool enable)          { sm_monotonic = enable; }

int16_t StraightMode_GetTargetSpeed(void)          { return sm_target_speed; }
int16_t StraightMode_GetAccelStep(void)            { return sm_accel_step; }
int16_t StraightMode_GetDecelStep(void)            { return sm_decel_step; }
float   StraightMode_GetMaxAccel(void)             { return sm_max_accel_mmss / 9800.0f; }
uint8_t StraightMode_GetCurveDetectMode(void)      { return sm_detect_mode; }
int16_t StraightMode_GetCurveErrorThreshold(void)  { return sm_curve_err_thresh; }
uint8_t StraightMode_GetCurveConfirmTicks(void)    { return sm_curve_confirm; }
float   StraightMode_GetGyroAngleThreshold(void)   { return sm_gyro_angle_thresh; }
uint8_t StraightMode_GetGyroAngleConfirmTicks(void){ return sm_gyro_angle_confirm; }
bool    StraightMode_GetMonotonicCheck(void)        { return sm_monotonic; }

/*===========================================================================
 * K3 缓启缓停单圈模式 (宽线+陀螺仪360°同时满足才停车)
 *===========================================================================*/

enum { LM_IDLE, LM_ACCEL, LM_CRUISE, LM_DECEL, LM_STOPPED };

static bool    lm_active          = false;
static uint8_t lm_state           = LM_IDLE;
static int16_t lm_cur_speed       = 0;
static bool    lm_wide_detected   = false;   /* 宽线已检测到 */
static uint32_t lm_start_ms       = 0;       /* 启动时刻 (屏蔽用) */

/* 独立 yaw 追踪 */
static float   lm_yaw_accumulated = 0.0f;
static float   lm_yaw_prev        = 0.0f;
static bool    lm_yaw_prev_valid  = false;

/* 参数 */
static int16_t lm_target_speed     = 225;
static int16_t lm_accel_step       = 2;
static int16_t lm_decel_step       = 2;
static int16_t lm_max_accel_mmss   = 1470;   /* 0.15g */
static float   lm_yaw_threshold    = 350.0f;
static uint8_t lm_wide_threshold   = 80;
static uint8_t lm_wide_min_count   = 3;
static uint16_t lm_wide_mask_ms    = 2000;

/*----------------------------------------------------------------------------*/
void LapMode_Init(void) { lm_active = false; lm_state = LM_IDLE; }

void LapMode_Start(void)
{
    lm_active          = true;
    lm_state           = LM_ACCEL;
    lm_cur_speed       = 0;
    lm_wide_detected   = false;
    lm_start_ms        = Get_Time();
    lm_yaw_accumulated = 0.0f;
    lm_yaw_prev_valid  = false;
}

void LapMode_Stop(void)
{
    lm_active = false;
    lm_state  = LM_IDLE;
    lm_cur_speed = 0;
    Motion_Stop();
    PID_Stop();
}

bool    LapMode_IsActive(void)  { return lm_active; }
int16_t LapMode_GetSpeed(void)  { return lm_cur_speed; }

void LapMode_Tick(void)
{
    if (!lm_active || lm_state == LM_STOPPED) return;

    /* IMU X 轴加速度监测 */
    float accel[3];
    IMU_GetAccelerometer(accel);
    int16_t ax_mmss = (int16_t)(accel[0] * 9800.0f);
    if (ax_mmss < 0) ax_mmss = -ax_mmss;

    /* yaw 累积 (全程) */
    {
    float euler[3];
    if (IMU_GetEuler(euler) == 0) {
        float cur_yaw = euler[2];
        if (lm_yaw_prev_valid && cur_yaw != lm_yaw_prev) {
            float delta = cur_yaw - lm_yaw_prev;
            if (delta > 180.0f)       delta -= 360.0f;
            else if (delta < -180.0f) delta += 360.0f;
            lm_yaw_accumulated += (delta < 0.0f) ? -delta : delta;
        }
        lm_yaw_prev       = cur_yaw;
        lm_yaw_prev_valid = true;
    }
    }

    switch (lm_state) {
    case LM_ACCEL:
        if (ax_mmss < lm_max_accel_mmss)
            lm_cur_speed += lm_accel_step;
        if (lm_cur_speed >= lm_target_speed) {
            lm_cur_speed = lm_target_speed;
            lm_state     = LM_CRUISE;
        }
        break;
    case LM_CRUISE:
        lm_cur_speed = lm_target_speed;
        /* 触发条件: 宽线已检测到 且 yaw>=阈值 */
        if (lm_wide_detected && lm_yaw_accumulated >= lm_yaw_threshold)
            lm_state = LM_DECEL;
        break;
    case LM_DECEL:
        lm_cur_speed -= lm_decel_step;
        if (lm_cur_speed <= 0) {
            lm_cur_speed = 0;
            lm_state     = LM_STOPPED;
            _do_stop(TRACK_STOP_LAP_MODE);
        }
        break;
    }
}

void LapMode_FeedSensor(uint8_t data[8])
{
    if (!lm_active || lm_state != LM_CRUISE) return;

    /* 启动后屏蔽期内忽略宽线 */
    uint32_t elapsed = Get_Time() - lm_start_ms;
    if (elapsed < lm_wide_mask_ms) return;

    int cnt = 0;
    for (int i = 0; i < 8; i++)
        if (data[i] > lm_wide_threshold) cnt++;
    if (cnt >= lm_wide_min_count)
        lm_wide_detected = true;
}

/* 当前帧是否是宽线帧 (用于跳过巡线, 避免质心计算干扰转向) */
bool LapMode_IsWideLineFrame(uint8_t data[8])
{
    if (!lm_active) return false;
    uint32_t elapsed = Get_Time() - lm_start_ms;
    if (elapsed < lm_wide_mask_ms) return false;
    int cnt = 0;
    for (int i = 0; i < 8; i++)
        if (data[i] > lm_wide_threshold) cnt++;
    return (cnt >= lm_wide_min_count);
}

/* 参数设置 */
void LapMode_SetTargetSpeed(int16_t v)      { if (v > 0) lm_target_speed = v; }
void LapMode_SetAccelStep(int16_t s)        { if (s > 0) lm_accel_step = s; }
void LapMode_SetDecelStep(int16_t s)        { if (s > 0) lm_decel_step = s; }
void LapMode_SetMaxAccel(float g)           { if (g > 0.0f) lm_max_accel_mmss = (int16_t)(g * 9800.0f); }
void LapMode_SetYawThreshold(float d)       { if (d > 0.0f) lm_yaw_threshold = d; }
void LapMode_SetWideLineThreshold(uint8_t t){ if (t > 0) lm_wide_threshold = t; }
void LapMode_SetWideLineMinCount(uint8_t n) { if (n > 0 && n <= 8) lm_wide_min_count = n; }
void LapMode_SetWideMaskMs(uint16_t ms)     { lm_wide_mask_ms = ms; }

int16_t  LapMode_GetTargetSpeed(void)       { return lm_target_speed; }
int16_t  LapMode_GetAccelStep(void)         { return lm_accel_step; }
int16_t  LapMode_GetDecelStep(void)         { return lm_decel_step; }
float    LapMode_GetMaxAccel(void)          { return lm_max_accel_mmss / 9800.0f; }
float    LapMode_GetYawThreshold(void)      { return lm_yaw_threshold; }
uint8_t  LapMode_GetWideLineThreshold(void) { return lm_wide_threshold; }
uint8_t  LapMode_GetWideLineMinCount(void)  { return lm_wide_min_count; }
uint16_t LapMode_GetWideMaskMs(void)        { return lm_wide_mask_ms; }

/*===========================================================================
 * 核心控制函数
 *===========================================================================*/

void Track_Line_Control(uint8_t data[8], int16_t base_speed)
{
    uint32_t num = 0, den = 0;
    int16_t  pos, error, z, actual_speed;
    uint32_t now_ms;

    /*---- 0. 宽线检测 (三倍线宽停车) ----*/
    if (wide_line_enabled) {
        /* 启动屏蔽期内忽略宽线 */
        if (wide_line_mask_ms > 0) {
            uint32_t elapsed = Get_Time() - wide_line_start_ms;
            if (elapsed < wide_line_mask_ms) goto skip_wide;
        }
        int wide_cnt = 0;
        for (int i = 0; i < 8; i++) {
            if (data[i] > wide_line_threshold) wide_cnt++;
        }
        if (wide_cnt >= wide_line_min_count) {
            _do_stop(TRACK_STOP_WIDE_LINE);
            return;
        }
    }
    skip_wide:

    /*---- 1. 直角弯模式匹配 (最优先, 在线还可见时就检测) ----*/
    if (sharp_enabled) {
        int left_cnt  = count_left_edge(data);
        int right_cnt = count_right_edge(data);

        if (left_cnt >= SHARP_DETECT_COUNT) {
            /* 左直角弯! */
            sharp_state     = SHARP_TURN;
            sharp_direction = 1;                    /* 左转 */
            sharp_lost_ms   = 0;
            goto apply_sharp_turn;
        }
        if (right_cnt >= SHARP_DETECT_COUNT) {
            /* 右直角弯! */
            sharp_state     = SHARP_TURN;
            sharp_direction = -1;                   /* 右转 */
            sharp_lost_ms   = 0;
            goto apply_sharp_turn;
        }
    }

    /*---- 2. 加权质心 ----*/
    for (int i = 0; i < 8; i++) {
        if (data[i] < noise_threshold) continue;
        uint32_t w = (uint32_t)data[i] * data[i];
        num += w * i * 100;
        den += w;
    }

    /*---- 3. 丢线处理 ----*/
    if (den == 0) {
        now_ms = Get_Time();

        /* 3a. 急转弯盲转 (SHARP_TURN → RECOVERY) */
        if (sharp_enabled && (sharp_state == SHARP_TURN
                           || sharp_state == SHARP_RECOVERY)) {

            if (sharp_state != SHARP_RECOVERY) {
                sharp_state   = SHARP_RECOVERY;
                sharp_lost_ms = now_ms;
            }

            uint32_t lost_dur = now_ms - sharp_lost_ms;

            if (lost_dur >= SHARP_LOST_TIMEOUT_MS) {
                _do_stop(TRACK_STOP_SHARP_TIMEOUT);
                return;
            }

            z = sharp_direction * sharp_z;
            actual_speed = (int16_t)(((int32_t)base_speed * sharp_speed_pct) / 100);
            if (actual_speed < 0) actual_speed = 0;

            dbg_position  = -1;
            dbg_error     = last_error;
            dbg_z         = z;
            dbg_speed     = actual_speed;
            dbg_lost_ms   = (uint16_t)lost_dur;
            dbg_sharp_st  = sharp_state;

            Motion_Car_Control(actual_speed, -z);
            return;
        }

        /* 3b. 普通丢线 → 直接停车 (由上层决定是否启动 IMU 转向) */
        _do_stop(TRACK_STOP_LOST_LINE);
        return;
    }

    /*---- 4. 线找到了 ----*/
    already_stopped = false;
    dbg_lost_ms   = 0;

    /* RECOVERY 中找回线 → 回到 TURN 继续判断 */
    if (sharp_state == SHARP_RECOVERY) {
        sharp_state      = SHARP_TURN;
        sharp_start_ms   = Get_Time();
    }

    /*---- 5. 计算位置和误差 ----*/
    pos   = (int16_t)(num / den);
    error = CENTER_POS - pos;

    if (error > 350)  error = 350;
    if (error < -350) error = -350;

    int16_t delta_error = error - last_error;

    /*---- 6. 急转弯退出判断 ----*/
    if (sharp_enabled && sharp_state == SHARP_TURN) {
        int16_t abs_err = (error < 0) ? -error : error;
        uint32_t turn_dur = Get_Time() - sharp_start_ms;
        if (abs_err < sharp_exit_error && turn_dur >= SHARP_MIN_TURN_MS) {
            /* 线回到中间 且 转过最小时长 → 直角弯过完了 */
            sharp_state     = SHARP_NORMAL;
            sharp_direction = 0;
        }
    }

    /*---- 7. 转向 + 速度 ----*/
    if (sharp_enabled && sharp_state >= SHARP_TURN) {
        /* 急转弯: 固定 Z + 固定降速 */
        z = sharp_direction * sharp_z;
        actual_speed = (int16_t)(((int32_t)base_speed * sharp_speed_pct) / 100);
        if (actual_speed < 0) actual_speed = 0;
        last_error = error;

    } else {
        /* 普通 PD (三区线性插值增益调度 + D 项自适应滤波) */
        int16_t abs_err  = (error < 0) ? -error : error;

        /* D 项低通滤波 (弯道区自适应降强, 减少滤波滞后) */
        uint8_t eff_strength = d_filter_strength;
        if (d_curve_adaptive && abs_err >= transition_high && d_filter_strength > 1) {
            eff_strength = d_filter_strength - 1;
        }
        if (eff_strength > 0) {
            filtered_delta = filtered_delta
                + ((delta_error - filtered_delta) >> eff_strength);
        } else {
            filtered_delta = delta_error;
        }

        /* 增益调度: 三区线性插值, 消除硬切换跳变 */
        int32_t use_kp, use_kd;
        if (abs_err < transition_low) {
            /* Zone 1: 纯直线增益 */
            use_kp = straight_kp;
            use_kd = straight_kd;
        } else if (abs_err >= transition_high) {
            /* Zone 3: 纯弯道增益 */
            use_kp = steering_kp;
            use_kd = steering_kd;
        } else {
            /* Zone 2: 线性插值过渡带 */
            int32_t t    = abs_err - transition_low;
            int32_t band = transition_high - transition_low;
            if (band > 0) {
                use_kp = straight_kp + ((steering_kp - straight_kp) * t) / band;
                use_kd = straight_kd + ((steering_kd - straight_kd) * t) / band;
            } else {
                use_kp = straight_kp;
                use_kd = straight_kd;
            }
        }

        int32_t p_term = (use_kp * error) / Q_SCALE;
        int32_t d_term = (use_kd * filtered_delta) / Q_SCALE;

        int32_t z_raw = p_term + d_term;
        if (z_raw >  Z_MAX) z_raw =  Z_MAX;
        if (z_raw < -Z_MAX) z_raw = -Z_MAX;
        z = (int16_t)z_raw;

        last_error = error;

        /* 弯道自适应减速 (沿用 abs_err 避免重复计算绝对值) */
        int16_t ratio    = (int16_t)(((int32_t)abs_err * 100) / 350);
        int16_t reduction = (int16_t)(((int32_t)curve_speed_reduce * ratio) / 100);
        actual_speed = (int16_t)(((int32_t)base_speed * (100 - reduction)) / 100);
        if (actual_speed < 0) actual_speed = 0;
    }

    last_z = z;

    /*---- 8. 执行 ----*/
    Motion_Car_Control(actual_speed, -z);

    dbg_position  = pos;
    dbg_error     = error;
    dbg_z         = z;
    dbg_speed     = actual_speed;
    dbg_sharp_st  = sharp_state;
    return;

    /* 直角弯模式匹配命中时直接跳到这里执行急转 */
apply_sharp_turn:
    sharp_start_ms = Get_Time();    /* 记录急转开始时刻 */
    /* 直接用原始 data 粗略计算质心 (只用于退出判断, 不全信) */
    for (int i = 0; i < 8; i++) {
        if (data[i] < noise_threshold) continue;
        uint32_t w = (uint32_t)data[i] * data[i];
        num += w * i * 100;
        den += w;
    }
    if (den > 0) {
        pos   = (int16_t)(num / den);
        error = CENTER_POS - pos;
    } else {
        pos   = -1;
        error = last_error;
    }
    if (error > 350)  error = 350;
    if (error < -350) error = -350;

    z = sharp_direction * sharp_z;
    actual_speed = (int16_t)(((int32_t)base_speed * sharp_speed_pct) / 100);
    if (actual_speed < 0) actual_speed = 0;

    last_error = error;
    last_z     = z;

    Motion_Car_Control(actual_speed, -z);

    dbg_position  = pos;
    dbg_error     = error;
    dbg_z         = z;
    dbg_speed     = actual_speed;
    dbg_sharp_st  = sharp_state;
}

/*===========================================================================
 * 调试接口
 *===========================================================================*/
int32_t  Track_Get_Kp(void)                { return steering_kp; }
int32_t  Track_Get_Kd(void)                { return steering_kd; }
int32_t  Track_Get_StraightKp(void)        { return straight_kp; }
int32_t  Track_Get_StraightKd(void)        { return straight_kd; }
int16_t  Track_Get_SwitchThreshold(void)   { return gain_switch_threshold; }
int16_t  Track_Get_TransitionLow(void)     { return transition_low; }
int16_t  Track_Get_TransitionHigh(void)    { return transition_high; }
uint8_t  Track_Get_DFilterStrength(void)   { return d_filter_strength; }
bool     Track_Get_DCurveAdaptive(void)    { return d_curve_adaptive; }
uint8_t  Track_Get_CurveSpeedReduce(void)  { return curve_speed_reduce; }
uint8_t  Track_Get_NoiseThreshold(void)    { return noise_threshold; }
bool     Track_Get_SharpTurnEnable(void)   { return sharp_enabled; }
int16_t  Track_Get_SharpZ(void)            { return sharp_z; }
uint8_t  Track_Get_SharpSpeedPct(void)     { return sharp_speed_pct; }
int16_t  Track_Get_SharpDetectThreshold(void){ return sharp_detect_threshold; }
bool     Track_Get_WideLineEnabled(void)     { return wide_line_enabled; }
uint8_t  Track_Get_WideLineThreshold(void)   { return wide_line_threshold; }
uint8_t  Track_Get_WideLineMinCount(void)    { return wide_line_min_count; }
uint16_t Track_Get_WideLineMaskMs(void)      { return wide_line_mask_ms; }
bool     Track_Get_YawLapEnabled(void)       { return yaw_lap_enabled; }
float    Track_Get_YawLapThreshold(void)     { return yaw_lap_threshold; }

int16_t  Track_Get_LinePosition(void)  { return dbg_position; }
int16_t  Track_Get_SteeringError(void) { return dbg_error; }
int16_t  Track_Get_SteeringZ(void)     { return dbg_z; }
int16_t  Track_Get_ActualSpeed(void)   { return dbg_speed; }
uint16_t Track_Get_LostCounter(void)   { return dbg_lost_ms; }
uint8_t  Track_Get_SharpState(void)    { return dbg_sharp_st; }
