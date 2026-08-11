/*===========================================================================
 * 编码器驱动 - 正交解码实现
 *
 * 引脚: 左轮 PB12(A)+PB6(B), 右轮 PB13(A)+PB7(B)
 *
 * 正交逻辑 (上升沿, 2 倍频):
 *   A↑ + B=0 → 反转(--)
 *   A↑ + B=1 → 正转(++)
 *   B↑ + A=0 → 正转(++)
 *   B↑ + A=1 → 反转(--)
 * 引脚: 右轮 PB12(A)+PB0(B), 左轮 PB13(A)+PB1(B)
 *===========================================================================*/

#include "encoder.h"

/*----------------------------------------------------------------------------
 * 静态变量
 *----------------------------------------------------------------------------*/
static ENCODER_RES motor_encoder_L;   /* 左: PB13(A) + PB1(B) */
static ENCODER_RES motor_encoder_R;   /* 右: PB12(A) + PB0(B) */

/* 调试计数器 */
volatile uint16_t dbg_irq_la;  /* PB12 中断次数 */
volatile uint16_t dbg_irq_lb;  /* PB0  中断次数 */
volatile uint16_t dbg_irq_ra;  /* PB13 中断次数 */
volatile uint16_t dbg_irq_rb;  /* PB1  中断次数 */

/*----------------------------------------------------------------------------
 * 编码器初始化
 *----------------------------------------------------------------------------*/
void encoder_init(void)
{
    /*
     * 编码器为开漏输出, 必须接上拉才能产生高电平。
     * 同时开启迟滞滤除机械触点抖动。
     * 重配全部四个引脚覆盖 SysConfig 的 RESISTOR_NONE + HYSTERESIS_DISABLE。
     */
    DL_GPIO_initDigitalInputFeatures(ENC_LA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_GPIO_initDigitalInputFeatures(ENC_LB_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_GPIO_initDigitalInputFeatures(ENC_RA_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_GPIO_initDigitalInputFeatures(ENC_RB_IOMUX,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_PULL_UP,
        DL_GPIO_HYSTERESIS_ENABLE, DL_GPIO_WAKEUP_DISABLE);

    DL_GPIO_setLowerPinsPolarity(GPIO_ENCODER_PORT, ENC_EDGE_ALL);
    DL_GPIO_clearInterruptStatus(GPIO_ENCODER_PORT, ENC_ALL_PINS);
    DL_GPIO_enableInterrupt(GPIO_ENCODER_PORT, ENC_ALL_PINS);

    /* NVIC */
    NVIC_ClearPendingIRQ(GPIOB_INT_IRQn);
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}

/*----------------------------------------------------------------------------
 * 获取编码器计数值
 *----------------------------------------------------------------------------*/
int get_encoder_count_L(void) { return motor_encoder_L.count; }
int get_encoder_count_R(void) { return motor_encoder_R.count; }

/*----------------------------------------------------------------------------
 * 获取编码器方向
 *----------------------------------------------------------------------------*/
ENCODER_DIR get_encoder_dir_L(void) { return motor_encoder_L.dir; }
ENCODER_DIR get_encoder_dir_R(void) { return motor_encoder_R.dir; }

/*----------------------------------------------------------------------------
 * 周期更新
 *----------------------------------------------------------------------------*/
void encoder_update_L(void)
{
    motor_encoder_L.count = motor_encoder_L.temp_count;
    motor_encoder_L.dir   = (motor_encoder_L.count >= 0) ? FORWARD : REVERSAL;
    motor_encoder_L.temp_count = 0;
}

void encoder_update_R(void)
{
    motor_encoder_R.count = motor_encoder_R.temp_count;
    motor_encoder_R.dir   = (motor_encoder_R.count >= 0) ? FORWARD : REVERSAL;
    motor_encoder_R.temp_count = 0;
}

/*----------------------------------------------------------------------------
 * 复位
 *----------------------------------------------------------------------------*/
void encoder_reset(void)
{
    motor_encoder_L.count = motor_encoder_L.temp_count = 0;
    motor_encoder_L.dir   = FORWARD;
    motor_encoder_R.count = motor_encoder_R.temp_count = 0;
    motor_encoder_R.dir   = FORWARD;
}

/*----------------------------------------------------------------------------
 * 读取原始 ISR 累加值 (调试用)
 *----------------------------------------------------------------------------*/
int encoder_get_raw_L(void) { return motor_encoder_L.temp_count; }
int encoder_get_raw_R(void) { return motor_encoder_R.temp_count; }

/*----------------------------------------------------------------------------
 * GPIOB 外部中断 (GROUP1)
 *
 * 四个独立 if 块, 每处理完一个引脚立即清除其中断,
 * 避免新边沿被延迟清除时误擦除。
 *----------------------------------------------------------------------------*/
void GROUP1_IRQHandler(void)
{
    uint32_t s;

    /* ======== 右轮 A 相 (PB12) ======== */
    s = DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_PORT, ENC_LA_PIN);
    if (s) {
        dbg_irq_la++;
        if (!DL_GPIO_readPins(GPIO_ENCODER_PORT, ENC_LB_PIN)) {
            motor_encoder_R.temp_count++;   /* B=0 → 正转 */
            DL_GPIO_togglePins(LED_PORT, LED_D1_PIN);
        } else
            motor_encoder_R.temp_count--;   /* B=1 → 反转 */
        DL_GPIO_clearInterruptStatus(GPIO_ENCODER_PORT, ENC_LA_PIN);
    }

    /* ======== 右轮 B 相 (PB0) ======== */
    s = DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_PORT, ENC_LB_PIN);
    if (s) {
        dbg_irq_lb++;
        if (!DL_GPIO_readPins(GPIO_ENCODER_PORT, ENC_LA_PIN))
            motor_encoder_R.temp_count--;   /* A=0 → 反转 */
        else {
            motor_encoder_R.temp_count++;   /* A=1 → 正转 */
            DL_GPIO_togglePins(LED_PORT, LED_D1_PIN);
        }
        DL_GPIO_clearInterruptStatus(GPIO_ENCODER_PORT, ENC_LB_PIN);
    }

    /* ======== 左轮 A 相 (PB13) ======== */
    s = DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_PORT, ENC_RA_PIN);
    if (s) {
        dbg_irq_ra++;
        if (!DL_GPIO_readPins(GPIO_ENCODER_PORT, ENC_RB_PIN))
            motor_encoder_L.temp_count--;   /* B=0 → 反转 */
        else
            motor_encoder_L.temp_count++;   /* B=1 → 正转 */
        DL_GPIO_clearInterruptStatus(GPIO_ENCODER_PORT, ENC_RA_PIN);
    }

    /* ======== 左轮 B 相 (PB1) ======== */
    s = DL_GPIO_getEnabledInterruptStatus(GPIO_ENCODER_PORT, ENC_RB_PIN);
    if (s) {
        dbg_irq_rb++;
        if (!DL_GPIO_readPins(GPIO_ENCODER_PORT, ENC_RA_PIN))
            motor_encoder_L.temp_count++;   /* A=0 → 正转 */
        else
            motor_encoder_L.temp_count--;   /* A=1 → 反转 */
        DL_GPIO_clearInterruptStatus(GPIO_ENCODER_PORT, ENC_RB_PIN);
    }
}
