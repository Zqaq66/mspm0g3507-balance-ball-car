/**
 * @file  camera_test.c
 * @brief K230 视觉模块 LCD 测试显示
 *
 * 在 LCD 右半区域显示 K230 串口接收的钢球追踪数据。
 * 参照 IMU_Test_Run() 模式, 每 100ms 刷新一次。
 *
 * LCD 布局 (每行 16 像素高):
 *   行0 — 标题 "CAMERA TEST"
 *   行1 — 累计接收字节数
 *   行2 — 球坐标 X / Y
 *   行3 — 偏移距离 offset_mm
 *   行4 — 追踪状态 (TRACKING / LOST / NO DATA)
 *   行5 — 累计有效帧数
 *
 * 由于 LCD 右侧用于其他显示 (timer), 此测试使用左侧 x=0~120 区域。
 */

#include "camera_test.h"
#include "camera_uart.h"
#include "lcd.h"
#include "stdio.h"    /* sprintf */

/* ---- LCD 显示参数 ---- */
#define TEST_COL_X        0       /* 起始 X 坐标 */
#define TEST_ROW_Y0       48      /* 行0 Y 坐标 (避开顶部 title 区域) */
#define TEST_ROW_H        16      /* 行高 */
#define TEST_FC           WHITE   /* 前景色 */
#define TEST_BC           BLACK   /* 背景色 */
#define TEST_SIZE         16      /* 字体大小 */

/* 便捷宏: 计算第 row 行的 Y 坐标 */
#define ROW_Y(row)       (TEST_ROW_Y0 + (row) * TEST_ROW_H)

/**
 * @brief 在 LCD 显示一行文本 (自动覆盖旧内容)
 * @param row  行号 (0~5)
 * @param str  显示字符串 (会覆盖该行左侧 ~180 像素区域)
 */
static void _show_line(uint8_t row, const char *str)
{
    LCD_ShowString(TEST_COL_X, ROW_Y(row), (const u8 *)str,
                   TEST_FC, TEST_BC, TEST_SIZE, 0);
}

/*===========================================================================
 * 主测试函数 / Main Test Function
 *===========================================================================*/

/**
 * @brief 摄像头串口数据测试显示
 *
 * 每 100ms 刷新一次 LCD, 显示:
 *   - 累计 RX 字节数 (调试用, 判断是否有数据流入)
 *   - 最新球坐标 (x, y)
 *   - 偏离距离 (offset_mm, 带符号)
 *   - 追踪状态 (TRACKING / LOST / NO DATA)
 *   - 累计有效帧数
 */
void Camera_Test_Run(void)
{
    /* 累计有效帧计数 (static, 跨调用保持) */
    static uint32_t s_frame_count  = 0;
    static uint32_t s_last_rxbytes = 0;  /* 上一帧的字节数, 检测变化 */
    char buf[24];

    /* ---- 读取最新数据 ---- */
    camera_ball_data_t ball;
    int has_data = Camera_GetBallData(&ball);
    uint32_t rxbytes = Camera_GetRxByteCount();

    /* ---- 帧计数: 每次有新有效帧到来时递增 ---- */
    if (has_data == 0 && rxbytes != s_last_rxbytes) {
        s_frame_count++;
        s_last_rxbytes = rxbytes;
    }

    /* ---- 行0: 标题 ---- */
    _show_line(0, "CAM TEST RX:");

    /* ---- 行1: 累计 RX 字节 ---- */
    sprintf(buf, "RX: %lu B", (unsigned long)rxbytes);
    _show_line(1, buf);

    /* ---- 行2: 球坐标 X / Y ---- */
    if (has_data == 0) {
        sprintf(buf, "X: %d Y: %d", ball.x, ball.y);
    } else {
        sprintf(buf, "X: --  Y: --");
    }
    _show_line(2, buf);

    /* ---- 行3: 偏离距离 offset_mm ---- */
    if (has_data == 0) {
        if (ball.offset_mm >= 0) {
            sprintf(buf, "OFF: +%d mm", ball.offset_mm);
        } else {
            sprintf(buf, "OFF: %d mm", ball.offset_mm);   /* 负数自带负号 */
        }
    } else {
        sprintf(buf, "OFF: -- mm");   /* 无数据占位 */
    }
    _show_line(3, buf);

    /* ---- 行4: 追踪状态 ---- */
    if (has_data != 0) {
        /* 尚未收到任何有效帧 */
        _show_line(4, "STAT: NO DATA");
    } else if (ball.x == -1) {
        /* 收到丢失帧 */
        _show_line(4, "STAT: LOST");
    } else {
        /* 正常追踪 */
        _show_line(4, "STAT: TRACKING");
    }

    /* ---- 行5: 累计有效帧数 ---- */
    sprintf(buf, "FRM: %lu", (unsigned long)s_frame_count);
    _show_line(5, buf);
}
