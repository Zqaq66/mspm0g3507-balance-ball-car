/**
 * @file  imu_test.c
 * @brief IMU 陀螺仪测试 —— LCD 实时数据显示 + 校准
 *
 * 3 页自动轮播:
 *   0 - 欧拉角 (Roll/Pitch/Yaw, 度)
 *   1 - 角速度 (Gyro X/Y/Z, rad/s)
 *   2 - 加速度 (Accel X/Y/Z, g)
 *
 * 不依赖 stdio (手动格式化浮点数，兼容 MicroLib)
 * 不修改任何现有文件
 */

#include "imu_test.h"
#include "imu_uart_driver.h"
#include "lcd.h"
#include "lcd_init.h"
#include "delay.h"

/*===========================================================================
 * 配置
 *===========================================================================*/

#define TEST_TASK_INTERVAL_MS   100     /* 测试函数调用周期 (ms)  */
#define PAGE_SWITCH_TICKS       (2000 / TEST_TASK_INTERVAL_MS)  /* 2秒切换 */


/*===========================================================================
 * 浮点数转字符串 (不依赖 sprintf, 兼容 MicroLib)
 *===========================================================================*/

/**
 * @brief 将浮点数格式化为 "sX.XX" 字符串 (一位小数)
 * @param buf   输出缓冲区 (至少 10 字节)
 * @param val   要格式化的值
 */
static void _ftoa_1(char *buf, float val)
{
    int i = 0;

    /* 符号 */
    if (val < 0.0f) {
        buf[i++] = '-';
        val = -val;
    } else {
        buf[i++] = ' ';
    }

    /* 整数部分 (支持 ≥100) */
    int ipart = (int)val;
    if (ipart >= 100) { buf[i++] = '0' + (char)((ipart / 100) % 10); }
    if (ipart >= 10)  { buf[i++] = '0' + (char)((ipart / 10)  % 10); }
    buf[i++] = '0' + (char)(ipart % 10);

    /* 小数点 + 一位小数 */
    buf[i++] = '.';

    float frac = val - (float)ipart;
    if (frac < 0.0f) frac = 0.0f;
    int dpart  = (int)(frac * 10.0f + 0.5f);
    if (dpart >= 10) dpart = 9;
    buf[i++] = '0' + (char)dpart;

    buf[i] = '\0';
}

/*===========================================================================
 * LCD 辅助显示
 *===========================================================================*/

/** LCD 宽度: 128, 高度: 160 (竖屏), 字体高度 16 → 每行 16px */

#define ROW_H       16
#define COL_LABEL    0
#define COL_VALUE   72
#define BG          BLACK
#define FG_TITLE    YELLOW
#define FG_LABEL    WHITE
#define FG_VALUE    GREEN

static void _show_title(const char *title)
{
    LCD_ShowString(0, 0, (const u8 *)title, FG_TITLE, BG, 16, 0);
}

static void _show_row(u8 row, const char *label, float val)
{
    u16 y = (u16)((row + 2) * ROW_H);  /* +2: 标题占2行 */
    char buf[10];

    /* 标签 */
    LCD_ShowString(COL_LABEL, y, (const u8 *)label, FG_LABEL, BG, 16, 0);

    /* 数值 */
    _ftoa_1(buf, val);
    LCD_ShowString(COL_VALUE, y, (const u8 *)buf, FG_VALUE, BG, 16, 0);
}

static void _show_status_line(const char *msg, u16 color)
{
    LCD_ShowString(0, (u16)(9 * ROW_H), (const u8 *)msg, color, BG, 16, 0);
}

/*===========================================================================
 * 传感器在线检测
 *===========================================================================*/

/**
 * @brief 加速度 Z 轴应始终 ≈1.0g (重力)
 *        若 |Z| < 0.05 连续超过 2 秒 → 判定离线
 */
static int _is_online(void)
{
    static int offline_count = 0;
    float accel[3];

    /* 从未收到过任何字节 → 立即判离线, 不等待宽容期 */
    if (IMU_GetRxByteCount() == 0) {
        return 0;
    }

    IMU_GetAccelerometer(accel);

    /* 检查 Z 轴是否有重力分量 (> 0.05g) */
    float az = (accel[2] < 0.0f) ? -accel[2] : accel[2];
    if (az < 0.05f) {
        if (++offline_count > (2000 / TEST_TASK_INTERVAL_MS)) {
            return 0;
        }
    } else {
        offline_count = 0;
    }
    return 1;
}

/*===========================================================================
 * 主测试函数
 *===========================================================================*/

/**
 * @brief 轮询 IMU 数据并显示在 LCD 上
 *
 * 自动轮播 3 页 (欧拉角 / 角速度 / 加速度), 每 ~2 秒切换
 */
void IMU_Test_Run(void)
{
    static u8  page       = 0;
    static u8  tick_count = 0;
    static int lcd_ready  = 0;
    float      data[4];
    int        online;

    /* 首次调用时初始化 LCD (LCD_Init 未被 System_Init 调用) */
    if (!lcd_ready) {
        LCD_Init();
        lcd_ready = 1;
    }

    /* 消费环形缓冲区，解析 IMU 帧 (替代显式调用 IMU_Process) */
    IMU_Process();

    online = _is_online();

    if (!online) {
        static uint8_t  captured_raw[12] = {0};
        static uint8_t  captured_len     = 0;
        static int      captured_once    = 0;
        uint32_t rx_cnt = IMU_GetRxByteCount();

        LCD_Fill(0, 0, 127, 159, BG);
        _show_title("IMU OFFLINE");

        if (rx_cnt == 0) {
            /* 一个字节都没收到 → 接线或供电问题 */
            captured_once = 0;  /* 重置抓拍 */
            LCD_ShowString(0, 48, (const u8 *)"No bytes RX!", RED, BG, 16, 0);
            LCD_ShowString(0, 72, (const u8 *)"TX->PA1 RX->PA0", GRAY, BG, 16, 0);
            LCD_ShowString(0, 96, (const u8 *)"Power: 3.3V/GND", GRAY, BG, 16, 0);
        } else {
            /* 一次性抓拍：仅保存第一组数据，之后冻结显示 */
            if (!captured_once) {
                captured_len  = (uint8_t)IMU_DumpRawBytes(captured_raw, 12);
                captured_once = 1;
            }

            char hex_buf[20];
            int  ypos = 32;

            LCD_ShowString(0, ypos, (const u8 *)"Bytes RX:", WHITE, BG, 16, 0);
            _ftoa_1(hex_buf, (float)rx_cnt);
            LCD_ShowString(80, ypos, (const u8 *)hex_buf, GREEN, BG, 16, 0);
            ypos += 24;

            LCD_ShowString(0, ypos, (const u8 *)"Raw[hex]:", GRAY, BG, 16, 0);
            ypos += 20;

            for (int row = 0; row < 2 && row * 6 < captured_len; ++row) {
                int off = 0;
                for (int col = 0; col < 6; ++col) {
                    int idx = row * 6 + col;
                    if (idx >= captured_len) break;
                    uint8_t b = captured_raw[idx];
                    hex_buf[off++] = "0123456789ABCDEF"[b >> 4];
                    hex_buf[off++] = "0123456789ABCDEF"[b & 0xF];
                    hex_buf[off++] = ' ';
                }
                hex_buf[off] = '\0';
                LCD_ShowString(0, (u16)ypos, (const u8 *)hex_buf, YELLOW, BG, 16, 0);
                ypos += 20;
            }

            LCD_ShowString(0, (u16)ypos, (const u8 *)"19200 baud", GRAY, BG, 12, 0);
        }
        return;
    }

    /* 页面切换 */
    ++tick_count;
    if (tick_count >= PAGE_SWITCH_TICKS) {
        tick_count = 0;
        ++page;
        if (page >= 3) page = 0;
    }

    /* 只在切换时清屏，减少闪烁 */
    if (tick_count == 0) {
        LCD_Fill(0, 0, 127, 159, BG);
    }

    switch (page) {

    case 0:  /* ---- 欧拉角 (度) ---- */
        if (tick_count == 0) {
            _show_title("IMU Euler(deg)");
        }
        IMU_GetEuler(data);
        _show_row(0, "R:", data[0]);
        _show_row(1, "P:", data[1]);
        _show_row(2, "Y:", data[2]);
        break;

    case 1:  /* ---- 角速度 (rad/s) ---- */
        if (tick_count == 0) {
            _show_title("IMU Gyro(rad/s)");
        }
        IMU_GetGyroscope(data);
        _show_row(0, "X:", data[0]);
        _show_row(1, "Y:", data[1]);
        _show_row(2, "Z:", data[2]);
        break;

    case 2:  /* ---- 加速度 (g) ---- */
        if (tick_count == 0) {
            _show_title("IMU Accel(g)");
        }
        IMU_GetAccelerometer(data);
        _show_row(0, "X:", data[0]);
        _show_row(1, "Y:", data[1]);
        _show_row(2, "Z:", data[2]);
        break;

    default:
        page = 0;
        break;
    }

    /* 底部状态栏 */
    char status[16] = "Page ";
    status[5] = '0' + (char)(page + 1);
    status[6] = '/';
    status[7] = '3';
    status[8] = '\0';
    _show_status_line(status, GRAY);
}

/*===========================================================================
 * 校准
 *===========================================================================*/
int IMU_Test_Calibrate(void)
{
    /* 提示校准开始 */
    LCD_Fill(0, 0, 127, 159, BG);
    _show_title("IMU Calib...");
    _show_status_line("Keep still!", YELLOW);

    int result = IMU_CalibrateImu();

    /* 显示结果 */
    LCD_Fill(0, 0, 127, 159, BG);
    if (result == 1) {
        _show_title("Calib OK");
        _show_status_line("IMU calibrated", GREEN);
    } else {
        _show_title("Calib FAIL");
        _show_status_line("Retry or check", RED);
    }
    delay_ms(1500);

    return result;
}
