/*===========================================================================
 * 编码器驱动 - 正交解码
 *
 * 引脚定义完全依赖 SysConfig (ti_msp_dl_config.h 中的 MENC_* 定义):
 *   MENC_EL_A = 右轮 A 相  MENC_EL_B = 右轮 B 相
 *   MENC_ER_A = 左轮 A 相  MENC_ER_B = 左轮 B 相
 *
 * 在 SysConfig 中修改编码器引脚后, 重新编译即可生效, 无需手动修改本文件。
 *===========================================================================*/

#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*----------------------------------------------------------------------------
 * 编码器引脚定义 (全部来自 SysConfig MENC_* 宏, 此处仅做命名别名)
 *
 * 映射关系:
 *   ENC_LA = MENC_EL_A (右轮 A, SysConfig 默认 PB12)
 *   ENC_LB = MENC_EL_B (右轮 B, SysConfig 默认 PB0)
 *   ENC_RA = MENC_ER_A (左轮 A, SysConfig 默认 PB13)
 *   ENC_RB = MENC_ER_B (左轮 B, SysConfig 默认 PB1)
 *----------------------------------------------------------------------------*/
#define GPIO_ENCODER_PORT   MENC_PORT

#define ENC_LA_PIN          MENC_EL_A_PIN
#define ENC_LA_IOMUX        MENC_EL_A_IOMUX

#define ENC_LB_PIN          MENC_EL_B_PIN
#define ENC_LB_IOMUX        MENC_EL_B_IOMUX

#define ENC_RA_PIN          MENC_ER_A_PIN
#define ENC_RA_IOMUX        MENC_ER_A_IOMUX

#define ENC_RB_PIN          MENC_ER_B_PIN
#define ENC_RB_IOMUX        MENC_ER_B_IOMUX

/* 所有编码器引脚 */
#define ENC_ALL_PINS        (ENC_LA_PIN | ENC_LB_PIN | ENC_RA_PIN | ENC_RB_PIN)

/*
 * 所有引脚上升沿触发 (引脚号必须与 SysConfig MENC_* 定义一致)
 * SysConfig 默认: PB12=pin12, PB0=pin0, PB13=pin13, PB1=pin1
 * 如果 SysConfig 中改了编码器引脚, 这里也需要同步修改 EDGE 宏!
 */
#define ENC_EDGE_ALL        (DL_GPIO_PIN_12_EDGE_RISE | \
                             DL_GPIO_PIN_0_EDGE_RISE  | \
                             DL_GPIO_PIN_13_EDGE_RISE | \
                             DL_GPIO_PIN_1_EDGE_RISE)

/*----------------------------------------------------------------------------
 * 类型定义
 *----------------------------------------------------------------------------*/
typedef enum {
    FORWARD  = 0,
    REVERSAL = 1
} ENCODER_DIR;

typedef struct {
    volatile int count;
    volatile int temp_count;
    ENCODER_DIR   dir;
} ENCODER_RES;

/*----------------------------------------------------------------------------
 * 函数声明
 *----------------------------------------------------------------------------*/
void encoder_init(void);

int  get_encoder_count_L(void);
int  get_encoder_count_R(void);

ENCODER_DIR get_encoder_dir_L(void);
ENCODER_DIR get_encoder_dir_R(void);

void encoder_update_L(void);
void encoder_update_R(void);

void encoder_reset(void);

int  encoder_get_raw_L(void);
int  encoder_get_raw_R(void);

/* 调试: 各引脚中断触发次数 */
extern volatile uint16_t dbg_irq_la;  /* PB12 A */
extern volatile uint16_t dbg_irq_lb;  /* PB6  B */
extern volatile uint16_t dbg_irq_ra;  /* PB13 A */
extern volatile uint16_t dbg_irq_rb;  /* PB7  B */

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H__ */
