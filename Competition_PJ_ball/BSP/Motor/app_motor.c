/*===========================================================================
 * 速度闭环 PID (Q10 定点数整数运算版)
 *
 * 数学公式: output = Kp×err + Ki×∫err + Kd×Δerr
 *
 * 时序:
 *   每 10ms → 读编码器, 累加到 g_acc
 *   每 50ms → 用 g_acc 算实际速度, 跑一次 PID, 更新 output
 *   每个 tick → 把 output (经死区处理) 发给电机
 *
 * 单位 (全部 Q10 定点数, scale = 1024):
 *   target: 编码器脉冲/10ms (Q10)
 *   actual: 编码器脉冲/50ms (Q10)
 *   output: PWM 占空比 (Q10, 右移10位得 0~1000)
 *===========================================================================*/

#include "app_motor.h"
#include <string.h>

#define PID_TICKS  5   /* PID 周期 = 5×10ms = 50ms */

/* 误差限幅: 防止 kp×err 溢出 int32_t
   安全值 = INT32_MAX / kp_max = 2,147,483,647 / 15360 ≈ 139810
   取 131072 (128×1024), 安全余量充足, 对应 ±128 脉冲/50ms */
#define PID_ERR_MAX  131072

/*----------------------------------------------------------------------------*/
static PID_Gains g_gains = {
    .kp      = 1024*15,      /* 8.0 × 1024 */
    .ki      = 1024*1,         /* 0.0 × 1024 */
    .kd      = 0,         /* 0.0 × 1024 */
    .i_max   = 1024*500,    /* 200.0 × 1024 */
    .out_max = 1024000    /* 1000.0 × 1024 */
};

static PID_State g_L, g_R;
static int32_t   g_acc_L, g_acc_R;   /* 50ms 内编码器脉冲累加 (原始整数) */
static int32_t   g_odom_L, g_odom_R; /* 总里程 (原始整数) */
static int       g_tick;             /* 10ms 计数 (0..4) */
static int32_t   g_tgt_L, g_tgt_R;   /* 目标 Q10 (脉冲/10ms) */
static bool      g_active;
static int16_t   g_dead_L = 80, g_dead_R = 80;

/*----------------------------------------------------------------------------*/
void Motor_Init(void)
{
    Motor_PWM_Init();
}

void PID_Init(void)
{
    Motor_PWM_Stop();
    memset(&g_L, 0, sizeof(g_L));
    memset(&g_R, 0, sizeof(g_R));
    g_acc_L = g_acc_R = g_odom_L = g_odom_R = 0;
    g_tick  = 0;
    g_tgt_L = g_tgt_R = 0;
    g_active = false;
}

void PID_SetGains(const PID_Gains *g)
    { g_gains = *g; g_L.i_sum = g_R.i_sum = 0; }
void PID_SetDeadZone(int16_t l, int16_t r)
    { g_dead_L = l; g_dead_R = r; }
int32_t PID_GetKp(void)       { return g_gains.kp; }
int32_t PID_GetKi(void)       { return g_gains.ki; }
int32_t PID_GetKd(void)       { return g_gains.kd; }
int16_t PID_GetDeadLeft(void) { return g_dead_L; }
int16_t PID_GetDeadRight(void){ return g_dead_R; }

/*----------------------------------------------------------------------------
 * 设置目标速度
 * left/right 单位: Q10 编码器脉冲/10ms (由 Motion_Car_Control 换算)
 *----------------------------------------------------------------------------*/
void PID_SetTarget(int32_t left, int32_t right)
{
    g_tgt_L = left;
    g_tgt_R = right;

    if (left == 0 && right == 0) {
        /* 停机: 清积分 + 停 PWM */
        g_active = false;
        g_L.i_sum = g_R.i_sum = 0;
        g_L.last_error = g_R.last_error = 0;
        g_L.output = g_R.output = 0;
        Motor_PWM_Stop();
    } else {
        g_active = true;
        g_tick = PID_TICKS - 1;   /* 下一 tick 立刻算 PID */
    }

    g_L.target = left;    /* 存一份给 LCD 显示用 */
    g_R.target = right;
}

/*----------------------------------------------------------------------------
 * 死区处理: Q10 转整数 PWM, 然后加死区
 *----------------------------------------------------------------------------*/
static int16_t clamp_out(int32_t v_Q10, int16_t dead)
{
    int16_t o = (int16_t)(v_Q10 >> PID_Q);   /* Q10 → 整数 PWM */        
    o += dead;              
    if (o > 1000)     o = 1000;
    return o;
}

/*----------------------------------------------------------------------------
 * PID_Tick — 每 10ms 由调度器调用
 *----------------------------------------------------------------------------*/
void PID_Tick(void)
{
    /* ---- 第 1 步: 读编码器, 累加 ---- */
    encoder_update_L();
    encoder_update_R();
    int32_t cL = get_encoder_count_L();   /* 本次 10ms 的脉冲数 */
    int32_t cR = get_encoder_count_R();
    g_acc_L += cL;  g_odom_L += cL;
    g_acc_R += cR;  g_odom_R += cR;

    /* ---- 第 2 步: 不激活时停电机 ---- */
    if (!g_active) {
        g_acc_L = g_acc_R = 0;
        g_tick  = 0;
        return;                           /* 不调 Motor_SetSpeed, PWM 已停 */
    }

    /* 第 3 步: 上一轮 output 发 PWM
     *
     * SWAP_MODE: 1=交换(左编码器驱动MOTOR_RIGHT), 0=直连(左编码器驱动MOTOR_LEFT)
     * 如果左右轮控制反了, 把 1 改成 0 试试 */
#define SWAP_MODE 1  /* 0=直连 1=交换, 如果左轮暴走就换另一个值 */
#if SWAP_MODE
    /* 交叉: g_L(左编码器) → MOTOR_RIGHT, g_R(右编码器) → MOTOR_LEFT */
    Motor_SetSpeed(MOTOR_RIGHT, clamp_out(g_L.output, g_dead_L));
    Motor_SetSpeed(MOTOR_LEFT,  clamp_out(g_R.output, g_dead_R));
#else
    /* 直连: g_L → MOTOR_LEFT, g_R → MOTOR_RIGHT */
    Motor_SetSpeed(MOTOR_LEFT,  clamp_out(g_L.output, g_dead_L));
    Motor_SetSpeed(MOTOR_RIGHT, clamp_out(g_R.output, g_dead_R));
#endif

    /* ---- 第 4 步: 等够 50ms 才跑 PID ---- */
    g_tick++;
    if (g_tick < PID_TICKS) return;
    g_tick = 0;

    /* ================================================================
     * 第 5 步: 跑 PID (每 50ms) — 全部 Q10 整数运算
     *
     *   err   = target(50ms) - actual(50ms)        误差 = 目标 - 实际
     *   P     = (Kp×err) >> Q                      比例: kp(Q10)×err(Q10)→Q20→Q10
     *   I_sum = I_sum + err     (抗饱和条件下)       积分累加
     *   I     = (Ki×I_sum) >> Q
     *   D     = (Kd×Δerr) >> Q                     微分
     *   out   = P + I + D                          合成输出 (Q10)
     * ================================================================ */
    int32_t err, p, d, out;

    /* ========== 左轮 PID ========== */
    g_L.actual = g_acc_L << PID_Q;          /* 脉冲计数 → Q10 */
    g_acc_L = 0;

    /* target 是 Q10 pulses/10ms, ×5 = pulses/50ms */
    err = g_tgt_L * PID_TICKS - g_L.actual;
    if (err >  PID_ERR_MAX) err =  PID_ERR_MAX;  /* 防乘法溢出 */
    if (err < -PID_ERR_MAX) err = -PID_ERR_MAX;
    g_L.error = err;

    /* P: kp(Q10)×err(Q10) → Q20 → >>10 → Q10 */
    p = (g_gains.kp * err) >> PID_Q;

    /* D: kd(Q10)×Δerr(Q10) → Q20 → >>10 → Q10 */
    d = (g_gains.kd * (err - g_L.last_error)) >> PID_Q;
    g_L.last_error = err;

    /* out = P + I + D  (积分项用旧 I_sum 计算, 不影响下面抗饱和判断) */
    out = p + ((g_gains.ki * g_L.i_sum) >> PID_Q) + d;

    /* --- 抗积分饱和 --- */
    if (out > g_gains.out_max) {
        out = g_gains.out_max;
        if (err > 0) g_L.i_sum -= err;       /* 撤回本次积分 */
    } else if (out < 0) {
        out = 0;
        if (err < 0) g_L.i_sum -= err;
    } else {
        g_L.i_sum += err;                    /* 正常累加积分 */
    }

    /* 积分硬限幅 (安全网) */
    if (g_L.i_sum >  g_gains.i_max) g_L.i_sum =  g_gains.i_max;
    if (g_L.i_sum < -g_gains.i_max) g_L.i_sum = -g_gains.i_max;

    g_L.output = out;

    /* ========== 右轮 PID (同上) ========== */
    g_R.actual = g_acc_R << PID_Q;
    g_acc_R = 0;

    err = g_tgt_R * PID_TICKS - g_R.actual;
    if (err >  PID_ERR_MAX) err =  PID_ERR_MAX;
    if (err < -PID_ERR_MAX) err = -PID_ERR_MAX;
    g_R.error = err;

    p = (g_gains.kp * err) >> PID_Q;
    d = (g_gains.kd * (err - g_R.last_error)) >> PID_Q;
    g_R.last_error = err;

    out = p + ((g_gains.ki * g_R.i_sum) >> PID_Q) + d;

    if (out > g_gains.out_max) {
        out = g_gains.out_max;
        if (err > 0) g_R.i_sum -= err;
    } else if (out < 0) {
        out = 0;
        if (err < 0) g_R.i_sum -= err;
    } else {
        g_R.i_sum += err;
    }
    if (g_R.i_sum >  g_gains.i_max) g_R.i_sum =  g_gains.i_max;
    if (g_R.i_sum < -g_gains.i_max) g_R.i_sum = -g_gains.i_max;

    g_R.output = out;
}

/*----------------------------------------------------------------------------*/
void PID_Stop(void)        { Motor_PWM_Stop(); PID_SetTarget(0, 0); }
const PID_State* PID_GetLeft(void)  { return &g_L; }
const PID_State* PID_GetRight(void) { return &g_R; }

/*----------------------------------------------------------------------------
 * 差速运动控制 (纯整数)
 * V_x: 线速度 mm/s, V_z: 角速度 °/s
 *
 * 换算: target_Q10 = (V_x × KX_Q20 + V_z × KZ_Q20) >> 10
 * KX_Q20 = Q² × ENC_PULSE_PER_REV × 0.01s / (π × WHEEL_DIAMETER_MM)
 * KZ_Q20 = Q² × (π/180 × CAR_HALF_TRACK_MM)
 *            × ENC_PULSE_PER_REV × 0.01s / (π × WHEEL_DIAMETER_MM)
 *
 * 输出: target 为 Q10 格式 pulses/10ms, 传给 PID_SetTarget
 *----------------------------------------------------------------------------*/
void Motion_Car_Control(int16_t V_x, int16_t V_z)
{
    if (V_x == 0 && V_z == 0) { Motion_Stop(); return; }

    /* target_Q20 = V_x × KX + V_z × KZ  →  >>10 = target_Q10 */
    int32_t tL = ((int32_t)V_x * KX_Q20 + (int32_t)V_z * KZ_Q20) >> 10;
    int32_t tR = ((int32_t)V_x * KX_Q20 - (int32_t)V_z * KZ_Q20) >> 10;
    PID_SetTarget(tL, tR);
}

void Motion_Stop(void) { PID_Stop(); }

void Get_Odometry(int32_t *l, int32_t *r)
{
    if (l) { *l = g_odom_L; g_odom_L = 0; }
    if (r) { *r = g_odom_R; g_odom_R = 0; }
}
