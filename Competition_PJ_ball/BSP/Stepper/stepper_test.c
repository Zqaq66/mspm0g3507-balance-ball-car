/**
 * @file  stepper_test.c
 * @brief 步进电机测试 —— 完全参照例程 empty.c 的流程
 *
 * 流程: 发送指令 → delay_ms(10) → stepper_uart_getCmd → 显示回传
 */

#include "stepper_test.h"
#include "stepper_uart.h"
#include "emm_v5.h"
#include "lcd.h"
#include "timer.h"
#include "stdio.h"

/* ---- 显示参数 ---- */
#define STP_COL_X        0
#define STP_ROW_Y0       32
#define STP_ROW_H        16
#define STP_FC           WHITE
#define STP_BC           BLACK
#define STP_SIZE         16
#define ROW_Y(r)         (STP_ROW_Y0 + (r) * STP_ROW_H)
#define PHASE_INTERVAL   3000    /* 3秒切换一次 */

static void _show_line(uint8_t row, const char *str)
{
    LCD_ShowString(STP_COL_X, ROW_Y(row), (const u8 *)str,
                   STP_FC, STP_BC, STP_SIZE, 0);
}

void Stepper_Test_Run(void)
{
    static uint8_t  phase       = 0;
    static uint32_t phase_start = 0;
    char buf[24];

    uint32_t now = Get_Time();

    /* ---- 阶段切换 (每 3s) ---- */
    if (now - phase_start >= PHASE_INTERVAL) {
        phase_start = now;
        phase++;
        if (phase > 2) phase = 0;
    }

    switch (phase) {

    /* ===== 阶段0: 空闲 ===== */
    case 0:
        _show_line(0, "STP:0 IDLE");
        _show_line(1, "---");
        _show_line(2, "---");
        _show_line(3, "---");
        break;

    /* ===== 阶段1: 读参数 (和例程完全一样的调用方式) ===== */
    case 1:
        Emm_V5_Read_Sys_Params(1, S_VBUS);
        delay_ms(10);
        stepper_uart_getCmd();

        sprintf(buf, "STP:1 RD VBUS");
        _show_line(0, buf);
        sprintf(buf, "RX:%d B", rxCount);
        _show_line(1, buf);
        if (rxCount > 0) {
            sprintf(buf, "OK %02X %02X %02X %02X",
                    rxCmd[0], rxCmd[1], rxCmd[2], rxCmd[3]);
        } else {
            sprintf(buf, "NO REPLY");
        }
        _show_line(2, buf);
        _show_line(3, "---");
        break;

    /* ===== 阶段2: 位置模式 (和例程完全一样的调用方式) ===== */
    case 2:
        Emm_V5_Pos_Control(1, 0, 1000, 0, 3200, 0, false);
        delay_ms(10);
        stepper_uart_getCmd();

        sprintf(buf, "STP:2 POS CW");
        _show_line(0, buf);
        sprintf(buf, "RX:%d B", rxCount);
        _show_line(1, buf);
        if (rxCount > 0) {
            sprintf(buf, "MOVE OK");
        } else {
            sprintf(buf, "NO REPLY");
        }
        _show_line(2, buf);
        _show_line(3, "---");
        break;

    default:
        phase = 0;
        break;
    }
}
