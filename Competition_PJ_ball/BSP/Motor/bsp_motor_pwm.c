/*===========================================================================
 * 电机驱动 - 底层实现 (TB6612 双引脚 H 桥)
 *===========================================================================*/

#include "bsp_motor_pwm.h"
#include "encoder.h"

static uint8_t pwm_running = 0;

/* 左电机: AIN1(PA13)=IN1, AIN2(PB13)=IN2 */
#define L_IN1_PORT  MDIR_AIN1_PORT   /* GPIOA */
#define L_IN1_PIN   MDIR_AIN1_PIN    /* DL_GPIO_PIN_13 */
#define L_IN2_PORT  MDIR_AIN2_PORT   /* GPIOB */
#define L_IN2_PIN   MDIR_AIN2_PIN    /* DL_GPIO_PIN_13 */
/* 右电机: BIN1(PB4)=IN1, BIN2(PB16)=IN2 */
#define R_IN1_PORT  MDIR_BIN1_PORT   /* GPIOB */
#define R_IN1_PIN   MDIR_BIN1_PIN    /* DL_GPIO_PIN_4  */
#define R_IN2_PORT  MDIR_BIN2_PORT   /* GPIOB */
#define R_IN2_PIN   MDIR_BIN2_PIN    /* DL_GPIO_PIN_16 */

#define PWM_INST  Motor_INST
#define PWM_CC0   GPIO_Motor_C0_IDX
#define PWM_CC1   GPIO_Motor_C1_IDX

/*
 * TB6612 真值表 (单通道):
 *   正转: IN1=L, IN2=H
 *   反转: IN1=H, IN2=L
 *   刹车: IN1=L, IN2=L
 */

void Motor_PWM_Init(void)
{
    DL_TimerA_stopCounter(PWM_INST);
    DL_TimerA_setCaptureCompareValue(PWM_INST, 1001, PWM_CC0);
    DL_TimerA_setCaptureCompareValue(PWM_INST, 1001, PWM_CC1);
    /* 所有 IN1/IN2 拉低 → 刹车状态 */
    DL_GPIO_clearPins(L_IN1_PORT, L_IN1_PIN);
    DL_GPIO_clearPins(L_IN2_PORT, L_IN2_PIN | R_IN1_PIN | R_IN2_PIN);
    pwm_running = 0;
}

void Motor_PWM_Stop(void)
{
    DL_TimerA_stopCounter(PWM_INST);
    /* 所有 IN1/IN2 拉低 → 刹车 */
    DL_GPIO_clearPins(L_IN1_PORT, L_IN1_PIN);
    DL_GPIO_clearPins(L_IN2_PORT, L_IN2_PIN | R_IN1_PIN | R_IN2_PIN);
    /* STBY 硬件拉高，无需软件控制 */
    pwm_running = 0;
}

void Motor_SetSpeed(uint8_t motor_id, int16_t speed)
{
    uint32_t ccr; bool fwd;

    if (speed > 1000) speed = 1000;
    if (speed < -1000) speed = -1000;

    if (speed == 0) {
        /* speed=0: 刹车本通道, 不清另一路方向/定时器 */
        if (motor_id == MOTOR_LEFT) {
            DL_GPIO_clearPins(L_IN1_PORT, L_IN1_PIN);
            DL_GPIO_clearPins(L_IN2_PORT, L_IN2_PIN);
            DL_TimerA_setCaptureCompareValue(PWM_INST, 1001, PWM_CC1);
        } else {
            DL_GPIO_clearPins(R_IN1_PORT, R_IN1_PIN);
            DL_GPIO_clearPins(R_IN2_PORT, R_IN2_PIN);
            DL_TimerA_setCaptureCompareValue(PWM_INST, 1001, PWM_CC0);
        }
        return;
    }

    if (!pwm_running) {
        DL_TimerA_startCounter(PWM_INST);
        /* STBY 硬件拉高，无需软件控制 */
        pwm_running = 1;
    }

    if (speed > 0)      { fwd = true;  ccr = 1000 - (uint32_t)speed; }
    else                { fwd = false; ccr = 1000 - (uint32_t)(-speed); }

    /*
     * TB6612: IN2 跟随 fwd (正转=H, 反转=L), IN1 与 IN2 互补
     * 注意: 左电机 IN1 在 GPIOA, IN2 在 GPIOB (不同端口, 需分别操作)
     *       右电机 IN1/IN2 均在 GPIOB, 可合并操作
     */
    if (motor_id == MOTOR_LEFT) {
        if (fwd) {
            DL_GPIO_clearPins(L_IN1_PORT, L_IN1_PIN);  /* IN1=L */
            DL_GPIO_setPins(L_IN2_PORT, L_IN2_PIN);    /* IN2=H */
        } else {
            DL_GPIO_setPins(L_IN1_PORT, L_IN1_PIN);    /* IN1=H */
            DL_GPIO_clearPins(L_IN2_PORT, L_IN2_PIN);  /* IN2=L */
        }
        DL_TimerA_setCaptureCompareValue(PWM_INST, ccr, PWM_CC1);
    } else {
        if (fwd) {
            DL_GPIO_clearPins(R_IN1_PORT, R_IN1_PIN);  /* IN1=L */
            DL_GPIO_setPins(R_IN2_PORT, R_IN2_PIN);    /* IN2=H */
        } else {
            DL_GPIO_setPins(R_IN1_PORT, R_IN1_PIN);    /* IN1=H */
            DL_GPIO_clearPins(R_IN2_PORT, R_IN2_PIN);  /* IN2=L */
        }
        DL_TimerA_setCaptureCompareValue(PWM_INST, ccr, PWM_CC0);
    }
}

void Encoder_Init(void)
{
    static uint8_t done = 0;
    if (done) return;
    encoder_init();
    done = 1;
}

int32_t Motor_ReadEncoder(uint8_t motor_id)
{
    int32_t c;
    if (motor_id == MOTOR_LEFT)  {
        encoder_update_L();
        c = get_encoder_count_L();
    } else {
        encoder_update_R();
        c = get_encoder_count_R();
    }
    return c;
}
