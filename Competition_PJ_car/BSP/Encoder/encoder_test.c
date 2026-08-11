/*===========================================================================
 * 编码器测试程序 - 实现
 *
 * 功能:
 *   1. LCD 实时显示左右编码器计数值和方向
 *   2. USART 周期性输出编码器数据（串口助手监控）
 *   3. 运行时复位（调用 Encoder_Test_Reset）
 *   4. 检测编码器信号是否活跃
 *
 * LCD 布局 (128x160, 字高16):
 *   Row 0:  "=== ENCODER TEST ==="
 *   Row 1:  "L:+12345 FWD A raw:12"
 *   Row 2:  "R:-6789 REV - raw: 8"
 *   Row 3:  "Tot L:12345 R:6789"
 *   Row 4:  "---------- 100ms -----"
 *   Row 5:  "LongPress:K2  Reset"
 *
 * USART 输出 (每 500ms):
 *   "[ENC] L=+12345 FWD | R=-6789 REV | Total L=12345 R=6789\r\n"
 *===========================================================================*/

#include "encoder_test.h"
#include "lcd.h"
#include "usart.h"
#include "stdio.h"
#include "string.h"
#include "timer.h"

/* 调试计数器 (定义在 encoder.c) */
extern volatile uint16_t dbg_irq_la, dbg_irq_lb, dbg_irq_ra, dbg_irq_rb;

/*----------------------------------------------------------------------------
 * 静态变量
 *----------------------------------------------------------------------------*/
static EncoderTestData test_L;
static EncoderTestData test_R;
static uint32_t last_uart_ms  = 0;
static int      prev_raw_L    = 0;
static int      prev_raw_R    = 0;

/*----------------------------------------------------------------------------
 * 辅助函数
 *----------------------------------------------------------------------------*/
static const char* dir_str(ENCODER_DIR dir)
{
    return (dir == FORWARD) ? "FWD" : "REV";
}

/*----------------------------------------------------------------------------
 * 初始化
 *----------------------------------------------------------------------------*/
void Encoder_Test_Init(void)
{
    Encoder_Test_Reset();

    LCD_Fill(0, 0,  128, 160, BLACK);       /* 清屏 */

    LCD_ShowString(0,  0,   (const u8 *)"=== ENCODER TEST ===", CYAN,  BLACK, 16, 0);
    LCD_ShowString(0,  64,  (const u8 *)"--------------------", GRAY,  BLACK, 16, 0);
    LCD_ShowString(0,  80,  (const u8 *)"LongPress: Reset",     GRAY,  BLACK, 16, 0);
}

/*----------------------------------------------------------------------------
 * 测试主函数 — 建议 50~100ms 调用一次
 *
 * 工作流程:
 *   1. 锁存 ISR 计数 → encoder_update() 刷新 count/dir 并清零 temp
 *   2. 读取 latched count 和实时 raw temp_count 同时显示
 *   3. 每 500ms 通过 USART 输出一行日志
 *
 * 注意: 如果同时启用了 PID_Tick(10ms),
 *       则该函数与 PID 竞争 encoder_update(), 测试期间建议关闭 PID。
 *----------------------------------------------------------------------------*/
void Encoder_Test_Tick(void)
{
    uint32_t now = Get_Time();
    char buf[100];
    int  raw_L, raw_R;

    /* ---- 1. 锁存编码器数据 ---- */
    encoder_update_L();
    encoder_update_R();

    test_L.count = get_encoder_count_L();
    test_L.dir   = get_encoder_dir_L();
    test_R.count = get_encoder_count_R();
    test_R.dir   = get_encoder_dir_R();

    /* 原始 ISR 累加值（update 后已清零，下一轮重新累加） */
    raw_L = encoder_get_raw_L();
    raw_R = encoder_get_raw_R();

    /* ---- 2. 累计脉冲总数 & 信号活跃检测 ---- */
    if (test_L.count != 0) {
        test_L.total  += (test_L.count > 0) ? test_L.count : (-test_L.count);
        test_L.active  = 1;
    } else {
        test_L.active  = 0;
    }

    if (test_R.count != 0) {
        test_R.total  += (test_R.count > 0) ? test_R.count : (-test_R.count);
        test_R.active  = 1;
    } else {
        test_R.active  = 0;
    }

    /* ---- 3. LCD 显示 ---- */
    /* 左编码器 */
    sprintf(buf, "L:%+6d %s %c %d",
            test_L.count, dir_str(test_L.dir),
            test_L.active ? '*' : '-', raw_L);
    LCD_ShowString(0, 16, (const u8 *)buf, WHITE, BLACK, 16, 0);

    /* 右编码器 */
    sprintf(buf, "R:%+6d %s %c %d",
            test_R.count, dir_str(test_R.dir),
            test_R.active ? '*' : '-', raw_R);
    LCD_ShowString(0, 32, (const u8 *)buf, WHITE, BLACK, 16, 0);

    /* 累计脉冲 */
    sprintf(buf, "Tot L:%-6d R:%-6d", test_L.total, test_R.total);
    LCD_ShowString(0, 48, (const u8 *)buf, GREEN, BLACK, 16, 0);

    /* 调试: 各引脚中断触发次数 */
    sprintf(buf, "LA:%u LB:%u RA:%u RB:%u",
            dbg_irq_la, dbg_irq_lb, dbg_irq_ra, dbg_irq_rb);
    LCD_ShowString(0, 64, (const u8 *)buf, YELLOW, BLACK, 16, 0);

    /* 调试: 实时引脚电平 (0/1) — PB12 PB0 PB13 PB1 */
    {
        uint32_t pins = DL_GPIO_readPins(GPIOB,
            DL_GPIO_PIN_12 | DL_GPIO_PIN_0 | DL_GPIO_PIN_13 | DL_GPIO_PIN_1);
        sprintf(buf, "12:%c 0:%c 13:%c 1:%c",
                (pins & DL_GPIO_PIN_12) ? '1' : '0',
                (pins & DL_GPIO_PIN_0)  ? '1' : '0',
                (pins & DL_GPIO_PIN_13) ? '1' : '0',
                (pins & DL_GPIO_PIN_1)  ? '1' : '0');
        LCD_ShowString(0, 80, (const u8 *)buf, MAGENTA, BLACK, 16, 0);
    }

    /* ---- 4. USART 输出 (500ms) ---- */
    if (now - last_uart_ms >= 500) {
        last_uart_ms = now;
        sprintf(buf, "[ENC] L=%+6d %s | R=%+6d %s | Tot L=%-6d R=%-6d\r\n",
                test_L.count, dir_str(test_L.dir),
                test_R.count, dir_str(test_R.dir),
                test_L.total, test_R.total);
        USART_SendString(buf);
    }

    prev_raw_L = raw_L;
    prev_raw_R = raw_R;
}

/*----------------------------------------------------------------------------
 * 复位
 *----------------------------------------------------------------------------*/
void Encoder_Test_Reset(void)
{
    encoder_reset();

    memset(&test_L, 0, sizeof(test_L));
    memset(&test_R, 0, sizeof(test_R));
    test_L.dir = FORWARD;
    test_R.dir = FORWARD;

    prev_raw_L = 0;
    prev_raw_R = 0;

    LCD_ShowString(0, 96, (const u8 *)"--- RESET ---    ", YELLOW, BLACK, 16, 0);
}

/*----------------------------------------------------------------------------
 * 获取测试数据
 *----------------------------------------------------------------------------*/
const EncoderTestData* Encoder_Test_GetData_L(void) { return &test_L; }
const EncoderTestData* Encoder_Test_GetData_R(void) { return &test_R; }
