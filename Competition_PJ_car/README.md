# MSPM0G3507 通用开发模板

基于 TI MSPM0G3507 (Cortex-M0+) 的裸机开发模板，使用 Keil MDK + TI SysConfig 工具链。

## 项目概述

| 项目 | 说明 |
|------|------|
| **MCU** | TI MSPM0G3507 (ARM Cortex-M0+, 80MHz) |
| **Flash** | 128 KB |
| **SRAM** | 64 KB (32KB + 32KB) |
| **IDE** | Keil MDK uVision 5 (ARMCLANG V6.21) |
| **SDK** | MSPM0 SDK v2.02.00.05 |
| **调试器** | CMSIS-DAP / J-Link (SWD 接口) |
| **RTOS** | 无（裸机 + 协作式任务调度器） |

## 目录结构

```
Competition_PJ/
├── main.c                  # 【用户编辑】主入口，任务函数和回调
├── empty.syscfg            # 【用户编辑】TI SysConfig 外设配置
├── ti_msp_dl_config.c      # 【自动生成】SysConfig 生成的外设初始化
├── ti_msp_dl_config.h      # 【自动生成】SysConfig 生成的外设宏定义
├── README.md               # 本文件
│
├── BSP/                    # 板级支持包
│   ├── Task/task.c,h       # 协作式任务调度器
│   ├── Timer/timer.c,h     # 系统毫秒时钟 + SysTick 钩子
│   ├── delay.c,h           # 微秒/毫秒延时函数
│   ├── usart.c,h           # 调试串口 (printf 输出)
│   ├── LED/led.c,h         # LED 控制
│   ├── Buzzer/buzzer.c,h   # 蜂鸣器控制 (PWM)
│   └── Key/key.c,h         # 按键驱动 (短按/长按检测)
│
├── keil/                   # Keil MDK 工程
│   ├── *.uvprojx           # 工程文件（双击打开）
│   ├── *.uvoptx            # 工程选项
│   ├── startup_*.s         # 启动文件 + 中断向量表
│   └── mspm0g3507.sct      # 链接脚本（内存布局）
│
├── ti/                     # TI MSPM0 DriverLib（不动）
└── keilkill.bat            # 编译产物清理脚本
```

## 快速开始

### 1. 打开工程

双击 `keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx` 用 Keil MDK 打开。

### 2. 编译

按 `F7` 编译工程。首次编译可能需要几分钟（DriverLib 较大）。

> **注意：** 构建前会自动运行 SysConfig 工具从 `empty.syscfg` 重新生成 `ti_msp_dl_config.c/h`。
> 如果没有安装 TI SysConfig，可以手动注释掉该构建前步骤。

### 3. 烧录

- 连接调试器（CMSIS-DAP 或 J-Link），按 `F8` 下载并调试
- 或按 `F7` 仅编译，然后通过其他工具烧录生成的 `OBJ/empty.hex`

### 4. 验证

连接串口（UART3, PA26=TX, PA25=RX, 115200 波特率, 8N1），上电后应看到：

```
=======================================
  MSPM0G3507 Template Ready!
  CPU: 80MHz | Flash: 128KB | SRAM: 64KB
=======================================
```

## SysConfig 配置外设

`empty.syscfg` 是 TI SysConfig 工具的配置文件，用于图形化配置引脚和外设。

### 默认配置的外设

| 外设 | 实例 | 引脚 | 用途 |
|------|------|------|------|
| GPIO (LED) | PORTB | PB2, PB3 | D1, D2 指示灯 |
| GPIO (KEY) | PORTA | PA2 | K1 按键输入 |
| UART (UART_0) | UART3 | PA26(TX), PA25(RX) | 调试串口 (115200) |
| I2C (Sensor) | I2C1 | PA16(SDA), PA15(SCL) | I2C 传感器总线 (400kHz) |
| PWM (BUZZER) | TIMA0 | PB24 | 蜂鸣器 PWM 输出 |
| Timer (TIMER_0) | TIMG0 | - | 系统 1ms 定时器 |
| SysTick | - | - | 1us 延时基准 |

### 修改步骤

1. 在 Keil 中右键 `empty.syscfg` → "Open with SysConfig"
2. 在图形界面中添加/删除/修改外设
3. 保存 → 重新编译（会自动重新生成 `ti_msp_dl_config.c/h`）

> 如果没有 SysConfig 界面，可以直接用文本编辑器编辑 `empty.syscfg`。

## 添加自定义任务

任务调度器在 `BSP/Task/task.c` 中。在 `tasks[]` 数组中添加或修改条目：

```c
// main.c 中实现你的任务函数
void My_Custom_Task(void) {
    // 每 50ms 执行一次
    printf("Hello from custom task!\r\n");
}

// BSP/Task/task.c 的 tasks[] 数组中注册
Task tasks[] = {
    {100, 0, APP_Task_100ms},   // 100ms 周期
    {10,  0, APP_Task_10ms},    // 10ms  周期
    {50,  0, My_Custom_Task},   // 你的自定义任务 ← 添加这行
};
```

任务函数在**主循环**中执行（非中断上下文），可以安全使用 `delay_ms()`、`printf()` 等。

## 添加新外设驱动

在 `BSP/` 下创建新目录，按此模板：

```
BSP/
└── MyDevice/
    ├── mydevice.h    # 头文件（API 声明 + 结构体定义）
    └── mydevice.c    # 实现文件
```

### mydevice.h 模板

```c
#ifndef __MYDEVICE_H__
#define __MYDEVICE_H__

#include "ti_msp_dl_config.h"

void MyDevice_Init(void);       // 初始化
void MyDevice_DoSomething(void); // 功能函数

#endif
```

### mydevice.c 模板

```c
#include "mydevice.h"

void MyDevice_Init(void) {
    // 使用 ti_msp_dl_config.h 中定义的外设常量
    // 例如: DL_GPIO_initDigitalOutput(MY_PIN_IOMUX);
}

void MyDevice_DoSomething(void) {
    // 你的驱动逻辑
}
```

然后在 Keil 工程中：
1. 右键 BSP 组 → "Add Existing Files" → 添加 `.c` 文件
2. 在 `main.c` 中 `#include "mydevice.h"` 并调用初始化函数

## API 参考

### 延时函数 (delay.h)

```c
void delay_ms(uint32_t ms);   // 毫秒延时（阻塞）
void delay_us(uint32_t us);   // 微秒延时（阻塞）
```

### 调试输出 (usart.h)

```c
printf("value = %d\r\n", val);           // printf 已重定向到 UART3
USART_SendString("Hello\r\n");           // 发送字符串
USART_SendData(0x55);                    // 发送单字节
```

### 系统时钟 (timer.h)

```c
uint32_t now = Get_Time();    // 获取系统运行毫秒数

// 在 main.c 中重写此函数，每 1ms 在中断中调用
void APP_SysTick_Hook(void) {
    // 你的 1ms 定时代码（中断上下文！）
}
```

### LED (led.h)

```c
LED1_Toggle();    // D1 翻转
LED2_Toggle();    // D2 翻转
LED_ON();         // D1 亮
LED_OFF();        // D1 灭
```

### 蜂鸣器 (buzzer.h)

```c
PWM_Buzzer_Init();      // 初始化（已在 main 中调用）
Buzzer_ON();             // 蜂鸣器开
Buzzer_OFF();            // 蜂鸣器关
Buzzer_Toggle();         // 蜂鸣器翻转
Beep_Times(3);           // 鸣叫 3 声（每声 100ms，阻塞）
bee_time = 500;          // 蜂鸣 500ms（非阻塞，需配合 APP_SysTick_Hook）
```

### 按键 (key.h)

```c
// 在 main.c 中重写这两个函数
void APP_Key_ShortPress_Hook(void) {
    // 短按处理
}
void APP_Key_LongPress_Hook(void) {
    // 长按处理 (约700ms)
}
```

## 钩子函数一览

所有用户可重写的弱函数（在 `main.c` 中定义即可覆盖）：

| 函数 | 调用频率 | 上下文 | 用途 |
|------|---------|--------|------|
| `APP_SysTick_Hook()` | 每 1ms | **中断 ISR** | 需要精确定时的操作 |
| `APP_Task_100ms()` | 每 100ms | 主循环 | 按键检测、状态机、心跳灯 |
| `APP_Task_10ms()` | 每 10ms | 主循环 | 传感器读取、快速轮询 |
| `APP_Key_ShortPress_Hook()` | 按键事件 | 主循环 | 短按处理 |
| `APP_Key_LongPress_Hook()` | 按键事件 | 主循环 | 长按处理 |

## 故障排查

### 编译报错：找不到文件

确认 `ti/` 目录下所有 DriverLib 文件完整。
首次使用建议在 Keil 中执行 Rebuild（而非 Build）。

### SysConfig 生成失败

检查 Keil 工程设置 → "Before Build/Rebuild" → 确认 SysConfig 路径正确。
如果未安装 SysConfig，可以禁用该构建前步骤。

### 串口无输出

- 确认波特率：115200, 8N1
- 确认 TX 引脚：PA26
- 确认 `USART_Init()` 已在 `main()` 中调用

### 蜂鸣器不响

- 确认 `PWM_Buzzer_Init()` 已调用
- 确认 `APP_SysTick_Hook()` 中调用了 `Buzzer_Handle()`
- 确认 `bee_time` 变量已设为正值

### 按键无反应

- 确认 K1 引脚：PA2，低电平触发
- 确认 `APP_Task_100ms()` 中调用了 `Key_Handle()`

### 如何彻底重置 SysConfig

删除 `ti_msp_dl_config.c` 和 `ti_msp_dl_config.h`，然后用 SysConfig 重新打开 `empty.syscfg` 并保存。
