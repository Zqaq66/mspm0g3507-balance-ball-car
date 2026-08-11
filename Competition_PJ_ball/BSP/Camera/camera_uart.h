/**
 * @file  camera_uart.h
 * @brief K230 视觉模块 UART 驱动 —— 公共接口与硬件定义
 *
 * 通信参数: 115200-8-N-1, 最高 60 Hz 自动上报
 * 硬件:    UART0 (CAMERA), PA1=RX, PA0=TX, BUSCLK=80 MHz
 * 协议帧:  AA 55 | x(int16 LE) | y(int16 LE) | offset_mm(int16 LE) | checksum
 *          固定 9 字节, checksum = XOR of bytes 2~7
 *
 * 使用方法:
 *   1. 在 main.c System_Init() 中调用 Camera_Init()
 *   2. 在 APP_Task_10ms() 中调用 Camera_Process()
 *   3. 需要数据时调用 Camera_GetBallData() 或 Camera_IsBallDetected()
 */

#ifndef CAMERA_UART_H
#define CAMERA_UART_H

#include <stdint.h>
#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/*===========================================================================
 * 硬件常量 / Hardware Constants
 *
 * 引脚定义完全依赖 SysConfig (ti_msp_dl_config.h 中的 CAMERA_* / GPIO_CAMERA_* 定义)
 * 在 SysConfig 中修改 CAMERA 引脚或波特率后, 重新编译即可生效。
 *===========================================================================*/

/* ---- UART 实例 (来自 SysConfig CAMERA_* 定义) ---- */
#define CAMERA_UART_INST                CAMERA_INST
#define CAMERA_UART_IRQHandler          CAMERA_INST_IRQHandler     /* UART0_IRQHandler */
#define CAMERA_UART_INT_IRQN            CAMERA_INST_INT_IRQN       /* UART0_INT_IRQn */
#define CAMERA_UART_IRQ_PRIORITY        (3U)   /* TIMG0=0, Track=1, IMU=2, Camera=3 */

/* ---- 引脚 (来自 SysConfig GPIO_CAMERA_* 定义, 默认 PA0=TX, PA1=RX) ---- */
#define CAMERA_UART_TX_PORT             GPIO_CAMERA_TX_PORT        /* GPIOA */
#define CAMERA_UART_TX_PIN              GPIO_CAMERA_TX_PIN         /* PA0 */
#define CAMERA_UART_TX_IOMUX            GPIO_CAMERA_IOMUX_TX       /* IOMUX_PINCM1 */
#define CAMERA_UART_TX_IOMUX_FUNC       GPIO_CAMERA_IOMUX_TX_FUNC

#define CAMERA_UART_RX_PORT             GPIO_CAMERA_RX_PORT        /* GPIOA */
#define CAMERA_UART_RX_PIN              GPIO_CAMERA_RX_PIN         /* PA1 */
#define CAMERA_UART_RX_IOMUX            GPIO_CAMERA_IOMUX_RX       /* IOMUX_PINCM2 */
#define CAMERA_UART_RX_IOMUX_FUNC       GPIO_CAMERA_IOMUX_RX_FUNC

/* ---- 波特率 (来自 SysConfig, 默认 115200 bps) ---- */
#define CAMERA_UART_CLOCK_FREQ_HZ       CAMERA_INST_FREQUENCY      /* 40000000 */
#define CAMERA_UART_BAUD_RATE           CAMERA_BAUD_RATE           /* 115200 */

/* ---- 环形缓冲区大小 ---- */
#define CAMERA_UART_RX_BUF_SIZE         (128U)  /* 128 字节, 60Hz 下可缓冲 ~14 帧 */

/*===========================================================================
 * 协议常量 / Protocol Constants
 *
 * 详细协议文档: C:\Users\zhou\Desktop\26电赛H题\K230\CV\uart_protocol.md
 *===========================================================================*/

#define CAMERA_FRAME_HEAD1              (0xAAU)  /* 帧头第1字节 */
#define CAMERA_FRAME_HEAD2              (0x55U)  /* 帧头第2字节 */
#define CAMERA_FRAME_TOTAL_LEN          (9U)     /* 完整帧: 2头 + 6数据 + 1校验 */
#define CAMERA_FRAME_DATA_LEN           (6U)     /* 数据区: x(2) + y(2) + offset_mm(2) */
#define CAMERA_FRAME_PAYLOAD_LEN        (7U)     /* 数据区 + 校验 = 6 + 1 */
#define CAMERA_FRAME_LOST_X             ((int16_t)(-1))  /* x == 0xFFFF 表示丢失 */

/*===========================================================================
 * 数据结构 / Data Structures
 *===========================================================================*/

/**
 * @brief 钢球追踪数据 (解码后的单帧)
 *
 * 坐标系: x: 0~319 (左→右), y: 0~239 (上→下)
 * offset_mm: 偏离目标线距离 mm, 负=偏左, 正=偏右
 */
typedef struct {
    int16_t x;           /**< X 坐标 (0~319), 0xFFFF = 丢失 */
    int16_t y;           /**< Y 坐标 (0~239) */
    int16_t offset_mm;   /**< 偏离距离 (mm), 约 ±125 */
    uint8_t is_valid;    /**< 1 = 已收到有效帧, 0 = 尚未收到任何帧 */
} camera_ball_data_t;

/*===========================================================================
 * 公共 API / Public API
 *===========================================================================*/

/**
 * @brief CAMERA UART0 硬件初始化
 *
 * 调用前提: SYSCFG_DL_init() 已执行 (GPIO + UART 时钟 + 电源已初始化)
 * 本函数仅执行: TX 输出使能、RX 上拉、禁用 TX 中断、NVIC 使能
 *
 * @note  在 main.c System_Init() 中调用一次
 */
void Camera_Init(void);

/**
 * @brief 消费环形缓冲区, 运行帧解析状态机
 *
 * 从环形缓冲逐字节读取, 按协议状态机提取完整 9 字节帧:
 *   1. 搜索帧头 0xAA 0x55
 *   2. 收齐 6 字节数据 + 1 字节 checksum
 *   3. XOR 校验通过后更新内部缓存
 *
 * @note  在 APP_Task_10ms() 中周期性调用 (100 Hz 消费, 远高于 60 Hz 输入)
 *        内部有 static 状态机, 断帧后可自动重同步
 */
void Camera_Process(void);

/**
 * @brief 读取最新解析成功的钢球数据
 *
 * @param out 用户提供的缓冲区, 接收数据副本
 * @return 0 = 成功, -1 = 尚未收到有效帧 (out 参数为 NULL 时也返回 -1)
 *
 * @note  非阻塞, 直接返回最新缓存值
 *        可在 APP_Task_10ms() 中调用, 供控制逻辑使用
 *
 * 使用示例:
 * @code
 *   camera_ball_data_t ball;
 *   if (Camera_GetBallData(&ball) == 0) {
 *       if (ball.x == -1) {
 *           // 球丢失 → 安全模式
 *       } else {
 *           // 用 ball.offset_mm 做 PID 控制
 *       }
 *   }
 * @endcode
 */
int Camera_GetBallData(camera_ball_data_t *out);

/**
 * @brief 判断钢球是否被检测到
 *
 * @return 1 = 球在视野中, 0 = 丢失或尚未收到数据
 *
 * @note  等价于 (Camera_GetBallData 成功 && x != -1)
 *        用于快速判断, 不关心具体坐标时使用
 */
int Camera_IsBallDetected(void);

/**
 * @brief 调试: 获取 ISR 已接收的原始字节总数
 * @return 自启动以来的累计 RX 字节数
 */
uint32_t Camera_GetRxByteCount(void);

/**
 * @brief 调试: 抓取最近收到的原始字节快照 (环形, 最多 64 字节)
 *
 * @param buf     用户提供的缓冲区
 * @param max_len 期望拷贝的字节数
 * @return 实际拷贝的字节数
 *
 * @note  用于诊断帧格式问题, 可在 LCD 或串口输出显示
 */
uint16_t Camera_DumpRawBytes(uint8_t *buf, uint16_t max_len);

#ifdef __cplusplus
}
#endif

#endif /* CAMERA_UART_H */
