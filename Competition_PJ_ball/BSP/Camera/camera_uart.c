/**
 * @file  camera_uart.c
 * @brief K230 视觉模块 UART 驱动实现
 *
 * 引脚依赖: 全部通过 camera_uart.h → ti_msp_dl_config.h (SysConfig)
 * 在 SysConfig 中修改 CAMERA 引脚后无需手动修改本文件。
 *
 * 模块组成:
 *   1. 环形缓冲区 (128 字节)
 *   2. XOR 校验计算
 *   3. 钢球数据内部缓存
 *   4. 帧数据解析 (小端 int16 提取)
 *   5. 帧解析状态机 (环形缓冲消费)
 *   6. 硬件初始化 (GPIO 由 SysConfig 管理, 本函数仅 NVIC + 引脚微调)
 *   7. UART0 RX 中断服务例程
 *   8. 公共数据读取 API + 调试 API
 *
 * 协议: 固定 9 字节二进制帧
 *   AA 55 | x(int16 LE) | y(int16 LE) | offset_mm(int16 LE) | checksum
 *   checksum = XOR of bytes 2~7
 *   丢失帧: x == 0xFFFF
 */

#include "camera_uart.h"

/*===========================================================================
 * 1. 环形缓冲区 / Ring Buffer
 *
 * ISR 写入 (_rxbuf_push), Camera_Process 读出 (_rxbuf_pop)
 * 单生产者(ISR) / 单消费者(主循环), 无需关中断
 *===========================================================================*/

static volatile uint8_t  s_rx_buffer[CAMERA_UART_RX_BUF_SIZE];
static volatile uint16_t s_rx_write_index = 0;  /* ISR 写入位置 */
static volatile uint16_t s_rx_read_index  = 0;  /* 主循环读出位置 */

/** 环形下标递增 */
static inline uint16_t _rxbuf_next(uint16_t index)
{
    return (uint16_t)((index + 1u) % CAMERA_UART_RX_BUF_SIZE);
}

/** 环形缓冲是否为空 */
static inline int _rxbuf_is_empty(void)
{
    return (s_rx_write_index == s_rx_read_index);
}

/**
 * @brief 推入一字节 (ISR 调用)
 *
 * 缓冲满时丢弃最旧字节, 防止死锁。
 * 128 字节 → 在最坏 60Hz 输入 + 100Hz 消费下不会满。
 */
static inline void _rxbuf_push(uint8_t byte_value)
{
    uint16_t next_index = _rxbuf_next(s_rx_write_index);
    if (next_index == s_rx_read_index) {
        /* 缓冲满: 丢弃最旧字节 */
        s_rx_read_index = _rxbuf_next(s_rx_read_index);
    }
    s_rx_buffer[s_rx_write_index] = byte_value;
    s_rx_write_index = next_index;
}

/**
 * @brief 弹出一字节 (Camera_Process 调用)
 * @param out_byte 接收字节的指针
 * @return 0 = 成功, -1 = 缓冲为空
 */
static inline int _rxbuf_pop(uint8_t *out_byte)
{
    if (_rxbuf_is_empty()) {
        return -1;
    }
    *out_byte = s_rx_buffer[s_rx_read_index];
    s_rx_read_index = _rxbuf_next(s_rx_read_index);
    return 0;
}

/*===========================================================================
 * 2. XOR 校验计算 / Checksum
 *
 * checksum = byte[0] ^ byte[1] ^ byte[2] ^ byte[3] ^ byte[4] ^ byte[5]
 * 校验范围: 数据区 6 字节 (x_L, x_H, y_L, y_H, off_L, off_H)
 * 不包含帧头, 不包含 checksum 自身
 *===========================================================================*/

/**
 * @brief 计算 6 字节数据区的 XOR 校验值
 * @param data 指向帧数据区首字节 (x 低字节)
 * @param len  数据长度 (固定 6)
 * @return XOR 校验值
 */
static uint8_t _calculate_xor_checksum(const uint8_t *data, uint8_t len)
{
    uint8_t cs = 0;
    for (uint8_t i = 0; i < len; i++) {
        cs ^= data[i];
    }
    return cs;
}

/*===========================================================================
 * 3. 钢球数据内部缓存 / Internal Cached Ball State
 *
 * 由 Camera_Process → _parse_frame_data 更新
 * 主循环通过 Camera_GetBallData / Camera_IsBallDetected 读取
 *===========================================================================*/

static volatile int16_t s_ball_x         = 0;
static volatile int16_t s_ball_y         = 0;
static volatile int16_t s_ball_offset_mm = 0;
static volatile uint8_t s_ball_valid     = 0;  /* 0 = 未收到有效帧, 1 = 已收到 */

/*===========================================================================
 * 4. 帧数据解析 / Parse Frame Data
 *
 * 从收齐的 6 字节数据区提取 x, y, offset_mm (小端 int16)
 * 直接写入内部缓存
 *===========================================================================*/

/**
 * @brief 解析数据区, 更新内部缓存
 *
 * @param frame_data 指向 6 字节数据区:
 *        [0]=x低字节, [1]=x高字节
 *        [2]=y低字节, [3]=y高字节
 *        [4]=offset低字节, [5]=offset高字节
 *
 * x == 0xFFFF 表示球丢失, 直接存入 -1 值由上层判断
 */
static void _parse_frame_data(const uint8_t *frame_data)
{
    /* 小端 int16 拼接: 低字节在前, 高字节在后 */
    int16_t x = (int16_t)(((uint16_t)frame_data[1] << 8) | (uint16_t)frame_data[0]);
    int16_t y = (int16_t)(((uint16_t)frame_data[3] << 8) | (uint16_t)frame_data[2]);
    int16_t offset_mm = (int16_t)(((uint16_t)frame_data[5] << 8) | (uint16_t)frame_data[4]);

    s_ball_x         = x;
    s_ball_y         = y;
    s_ball_offset_mm = offset_mm;
    s_ball_valid     = 1;  /* 标记已收到有效帧 (包括丢失帧) */
}

/*===========================================================================
 * 5. 帧解析状态机 / Frame Parser State Machine
 *
 * 在 Camera_Process() 中调用 (APP_Task_10ms, 100 Hz)
 * 从环形缓冲逐字节消费, 按协议搜索 9 字节完整帧
 *
 * 状态转换:
 *   HEAD1  ──(0xAA)──► HEAD2
 *   HEAD2  ──(0x55)──► COLLECT (data_idx=0)
 *          ──(0xAA)──► HEAD2 (重同步: 处理 0xAA 0xAA 0x55 重叠情况)
 *          ──(其他)──► HEAD1
 *   COLLECT ──(收齐7字节)──► 校验 → 解析 → HEAD1
 *
 * 7 字节 = 6 数据 (x,y,offset) + 1 checksum
 *===========================================================================*/

/** 帧解析状态枚举 */
enum {
    CAMERA_RX_HEAD1 = 0,   /* 等待帧头第1字节 0xAA */
    CAMERA_RX_HEAD2,       /* 等待帧头第2字节 0x55 */
    CAMERA_RX_COLLECT      /* 收集中: 6 字节数据 + 1 字节 checksum */
};

/**
 * @brief 消费环形缓冲, 运行帧解析状态机
 *
 * @note  每次调用会一次性消费完缓冲中所有字节 (while 循环)
 *        状态机内部有 static 变量, 断帧后自动重新同步到帧头
 *        100 Hz 调用, 60 Hz 输入 — 不会积压
 */
void Camera_Process(void)
{
    static uint8_t  rx_state   = CAMERA_RX_HEAD1;           /* 当前状态 */
    static uint8_t  frame_buf[CAMERA_FRAME_PAYLOAD_LEN];    /* 7字节: 6数据 + 1校验 */
    static uint8_t  data_index = 0;                          /* 已收集字节数 */
    uint8_t byte_val;

    /* 一次性消费缓冲中所有字节 */
    while (_rxbuf_pop(&byte_val) == 0) {

        switch (rx_state) {

        /* ---- 等待帧头第1字节 0xAA ---- */
        case CAMERA_RX_HEAD1:
            if (byte_val == CAMERA_FRAME_HEAD1) {
                rx_state = CAMERA_RX_HEAD2;   /* 找到 0xAA, 进入 HEAD2 */
            }
            /* 不是 0xAA 则忽略, 继续等待 */
            break;

        /* ---- 等待帧头第2字节 0x55 ---- */
        case CAMERA_RX_HEAD2:
            if (byte_val == CAMERA_FRAME_HEAD2) {
                /* 找到完整帧头 → 开始收集数据 */
                rx_state   = CAMERA_RX_COLLECT;
                data_index = 0;
            } else if (byte_val == CAMERA_FRAME_HEAD1) {
                /* 0xAA 出现在 HEAD2: 可能是新帧的帧头
                 * 留在 HEAD2 不处理, 以此 0xAA 作为新帧的 sync1 */
                /* (no-op: stay in HEAD2) */
            } else {
                /* 不是 0x55 也不是 0xAA → 帧头错误, 回退 */
                rx_state = CAMERA_RX_HEAD1;
            }
            break;

        /* ---- 收集 7 字节 (6数据 + 1校验) ---- */
        case CAMERA_RX_COLLECT:
            frame_buf[data_index++] = byte_val;

            if (data_index >= CAMERA_FRAME_PAYLOAD_LEN) {
                /* 收齐 7 字节: 前6字节为数据, 第7字节为 checksum */
                uint8_t checksum = _calculate_xor_checksum(frame_buf, CAMERA_FRAME_DATA_LEN);
                if (checksum == frame_buf[CAMERA_FRAME_DATA_LEN]) {
                    /* 校验通过 → 解析并更新缓存 */
                    _parse_frame_data(frame_buf);
                }
                /* 无论校验是否通过, 回到帧头搜索 */
                rx_state = CAMERA_RX_HEAD1;
            }
            break;

        default:
            rx_state = CAMERA_RX_HEAD1;
            break;
        }
    }
}

/*===========================================================================
 * 6. 硬件初始化 / Hardware Initialization
 *
 * GPIO 引脚复用由 SysConfig (SYSCFG_DL_GPIO_init) 管理,
 * SYSCFG_DL_CAMERA_init() 已完成 UART 寄存器级初始化
 * (时钟/波特率/模式/中断使能)。
 *
 * 本函数仅执行:
 *   - TX 引脚输出使能
 *   - RX 引脚上拉 (防悬空噪声)
 *   - 禁用 TX 中断 (SysConfig 同时开了 RX+TX, TX 空闲中断会狂触发)
 *   - NVIC 清挂起、设优先级、使能
 *
 * @note  必须在 SYSCFG_DL_init() 之后调用
 *===========================================================================*/

void Camera_Init(void)
{
    /* TX 引脚: 使能输出驱动 (即使只收不发, 保持引脚状态确定) */
    DL_GPIO_enableOutput(CAMERA_UART_TX_PORT, CAMERA_UART_TX_PIN);

    /* RX 引脚: 加内部上拉 (直接 RMW IOMUX, 保留 SysConfig 外设功能配置)
     * 上拉可减小 K230 未连接时的悬空噪声 */
    IOMUX->SECCFG.PINCM[CAMERA_UART_RX_IOMUX] |= (uint32_t)DL_GPIO_RESISTOR_PULL_UP;

    /* RX 引脚禁用输出 (输入模式) */
    DL_GPIO_disableOutput(CAMERA_UART_RX_PORT, CAMERA_UART_RX_PIN);

    /* 禁用 TX 中断: SysConfig 同时使能了 RX + TX,
     * TX FIFO 空时会持续触发中断, 必须禁用 */
    DL_UART_Main_disableInterrupt(CAMERA_UART_INST,
                                   DL_UART_MAIN_INTERRUPT_TX);

    /* NVIC: 清挂起 → 设优先级 → 使能 */
    NVIC_ClearPendingIRQ(CAMERA_UART_INT_IRQN);
    NVIC_SetPriority(CAMERA_UART_INT_IRQN, CAMERA_UART_IRQ_PRIORITY);
    NVIC_EnableIRQ(CAMERA_UART_INT_IRQN);
}

/*===========================================================================
 * 7. UART0 RX 中断服务例程 / ISR
 *
 * 极简 ISR: 从 UART RX FIFO 读取一字节 → 推入环形缓冲
 * 不做帧解析 (留给 Camera_Process)
 *
 * 同时维护一个 64 字节原始快照, 供调试用
 *===========================================================================*/

static volatile uint32_t s_rx_byte_count = 0;  /* ISR 累计接收字节数 (调试用) */
static volatile uint8_t  s_raw_dump[64];       /* 最近 64 字节原始快照 */
static volatile uint8_t  s_raw_dump_idx = 0;

/**
 * @brief CAMERA (UART0) RX 中断处理
 *
 * 被 NVIC 触发后, 从 UART RX FIFO 读取一字节并推入环形缓冲。
 * 仅处理 RX 中断, 其他中断源 (TX/错误) 直接忽略。
 */
void CAMERA_INST_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(CAMERA_UART_INST)) {

    case DL_UART_IIDX_RX: {
        uint8_t byte_val = DL_UART_Main_receiveData(CAMERA_UART_INST);

        /* 调试计数 */
        s_rx_byte_count++;
        s_raw_dump[s_raw_dump_idx] = byte_val;
        s_raw_dump_idx = (uint8_t)((s_raw_dump_idx + 1) % 64);

        /* 直接推入环形缓冲, 不做解析 */
        _rxbuf_push(byte_val);
        break;
    }

    default:
        /* TX / 错误中断: 忽略 */
        break;
    }
}

/*===========================================================================
 * 8. 公共数据读取 API / Public Data Read Functions
 *
 * 非阻塞: 直接返回 volatile 缓存的最新值
 *===========================================================================*/

/**
 * @brief 读取最新钢球数据
 *
 * @param out 用户提供的缓冲区 (不能为 NULL)
 * @return 0 = 成功, -1 = 尚未收到有效帧
 *
 * 使用示例:
 * @code
 *   camera_ball_data_t ball;
 *   if (Camera_GetBallData(&ball) == 0) {
 *       if (ball.x == -1) {
 *           // 球丢失 → 安全模式
 *           motor_stop();
 *       } else {
 *           // 正常追踪 → 用 offset_mm 做 PID
 *           float error = (float)ball.offset_mm;
 *           motor_set(pid_compute(error));
 *       }
 *   }
 * @endcode
 */
int Camera_GetBallData(camera_ball_data_t *out)
{
    if (!out)       return -1;
    if (!s_ball_valid) return -1;

    out->x         = s_ball_x;
    out->y         = s_ball_y;
    out->offset_mm = s_ball_offset_mm;
    out->is_valid  = 1;
    return 0;
}

/**
 * @brief 快速判断球是否在视野中
 *
 * @return 1 = 球检测到, 0 = 丢失或未收到数据
 *
 * 等价于 Camera_GetBallData 成功且 x != 0xFFFF,
 * 但更简洁, 适合只需要判定有无球的场景。
 */
int Camera_IsBallDetected(void)
{
    return (s_ball_valid && s_ball_x != CAMERA_FRAME_LOST_X) ? 1 : 0;
}

/**
 * @brief 调试: 获取已接收原始字节总数
 */
uint32_t Camera_GetRxByteCount(void)
{
    return s_rx_byte_count;
}

/**
 * @brief 调试: 抓取最近收到的原始字节快照
 *
 * 缓冲区为环形 64 字节:
 *   未绕回 (total < 64): 有效数据在 [0, s_raw_dump_idx)
 *   已绕回 (total >= 64): 最旧数据在 s_raw_dump_idx 处
 *
 * @param buf     用户提供的缓冲区
 * @param max_len 期望拷贝的字节数
 * @return 实际拷贝的字节数
 */
uint16_t Camera_DumpRawBytes(uint8_t *buf, uint16_t max_len)
{
    if (!buf || max_len == 0) return 0;

    uint32_t total = s_rx_byte_count;
    uint8_t  count;
    uint8_t  valid = (uint8_t)((total < 64U) ? (uint8_t)total : 64U);

    count = (uint8_t)((valid < max_len) ? valid : (uint8_t)max_len);
    if (count == 0) return 0;

    /* 确定起始位置: 未绕回从 0 开始, 已绕回从当前位置开始 */
    uint8_t start = (total < 64U) ? 0 : s_raw_dump_idx;

    for (uint8_t i = 0; i < count; ++i) {
        buf[i] = s_raw_dump[(start + i) % 64];
    }
    return count;
}
