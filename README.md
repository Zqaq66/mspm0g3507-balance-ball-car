# 🎯 mspm0g3507-balance-ball-car

> **电赛 H 题 · 车载平衡滚球运动控制系统** —— 基于 TI MSPM0G3507 的高实时性嵌入式竞赛系统

![License](https://img.shields.io/github/license/Zqaq66/mspm0g3507-balance-ball-car)
![Language](https://img.shields.io/github/languages/top/Zqaq66/mspm0g3507-balance-ball-car)
![Stars](https://img.shields.io/github/stars/Zqaq66/mspm0g3507-balance-ball-car)
![Platform](https://img.shields.io/badge/platform-MSPM0G3507-orange)
![MCU](https://img.shields.io/badge/MCU-ARM%20Cortex--M0%2B-00979D)
![Build](https://img.shields.io/badge/build-Keil%20MDK%20%7C%20ARMCLANG-blue)

---

## 📖 项目简介

面向全国大学生电子设计竞赛 H 题的完整嵌入式解决方案：以 **TI MSPM0G3507**（Cortex-M0+，80MHz）为控制核心，构建**车载平衡滚球运动控制系统**。系统包含滚球控制与巡线竞速两大子系统，融合视觉追踪、闭环运动控制、多任务协作调度等关键技术，实现钢球的高精度位置控制与高速巡线竞速。

| 子系统 | 职责 |
|--------|------|
| 🟢 `Competition_PJ_ball/` | 滚球控制：K230 视觉追踪 + 步进电机闭环调平 |
| 🚗 `Competition_PJ_car/` | 巡线竞速：八路灰度巡线 + IMU 精准转向 |

---

## 🏗️ 系统架构

```mermaid
graph TB
    subgraph 滚球子系统 [Competition_PJ_ball]
        K230[K230 视觉模块] -->|UART 钢球坐标| Parser[坐标解析器]
        Parser --> PID[位置/速度 PID]
        PID --> Stepper[Emm_V5 步进电机]
        Stepper --> Plate[调平板]
        Encoder[编码器] --> PID
    end

    subgraph 巡线子系统 [Competition_PJ_car]
        Gray[八路灰度传感器] --> Track[巡线控制]
        IMU[IMU 姿态传感] --> Turn[精准转向]
        Track --> M1[直流电机 PID]
        Turn --> M1
    end

    subgraph 内核 [MSPM0G3507 内核]
        Task[协作式任务调度器]
        SysTick[1ms 系统时钟]
    end

    Task --> PID
    Task --> Track
    SysTick --> Task
```

**实时性设计**：裸机 + 协作式任务调度器，1ms 系统节拍，关键控制环路（PID/巡线）独占时隙，避免 RTOS 上下文切换开销，保障控制确定性。

---

## ✨ 核心特性

- 🎯 **高精度滚球控制** — K230 视觉实时追踪钢球坐标，位置-速度双环 PID，步进电机闭环调平
- 🏎️ **高速巡线竞速** — 八路灰度传感器 + IMU 融合，支持弧线转向与原地旋转
- ⚙️ **模块化 BSP** — 任务调度器 / 定时器 / 电机 / 编码器 / IMU / LCD / 按键 全外设驱动分层封装
- 🔬 **工业级工具链** — TI SysConfig 图形化外设配置 + Keil MDK (ARMCLANG V6.21) + MSPM0 SDK
- 📟 **可视化调试** — LCD 实时状态显示、调试串口 printf 日志、模块自检程序

---

## 🧰 硬件平台

| 组件 | 型号 | 说明 |
|------|------|------|
| 主控 | **TI MSPM0G3507** | ARM Cortex-M0+ @ 80MHz / 128KB Flash / 64KB SRAM |
| 视觉 | **K230** | 钢球追踪，Camera UART (115200) |
| 驱动 | **Emm_V5 步进电机驱动** | 闭环步进控制，UART 指令 |
| 电机 | 直流减速电机 ×4 | PID 闭环调速 |
| 传感 | 八路灰度 / IMU / 编码器×4 | 巡线、姿态、速度反馈 |
| 显示 | LCD 屏 | 状态可视化 |
| 调试 | CMSIS-DAP / J-Link | SWD 接口 |

---

## 💻 开发环境

| 工具 | 版本 |
|------|------|
| IDE | Keil MDK uVision 5（ARMCLANG V6.21） |
| SDK | MSPM0 SDK v2.02.00.05 |
| 代码生成 | TI SysConfig |
| 调试器 | CMSIS-DAP / J-Link（SWD） |
| 调度模型 | 裸机 + 协作式任务调度器 |

---

## 📁 目录结构

```
mspm0g3507-balance-ball-car/
├── Competition_PJ_ball/          # 🟢 滚球控制子系统
│   ├── main.c                    # 主入口：任务函数与回调注册
│   ├── empty.syscfg              # SysConfig 外设配置（可视化编辑）
│   ├── BSP/                      # 板级支持包
│   │   ├── Task/                 #   协作式任务调度器
│   │   ├── Timer/                #   1ms 系统时钟（SysTick）
│   │   ├── Motor/                #   PWM 电机驱动
│   │   ├── Encoder/              #   编码器测速
│   │   ├── BallControl/          #   滚球平衡控制
│   │   ├── Camera/               #   K230 视觉通信
│   │   ├── Stepper/              #   步进电机 FIFO 控制
│   │   ├── IMU/                  #   姿态传感与转向
│   │   ├── Track_LineControl/    #   八路灰度巡线
│   │   └── LCD/ Key/ Tuner/      #   显示/按键/调参
│   ├── keil/                     # Keil 工程（.uvprojx）
│   ├── ti/                       # TI MSPM0 SDK 驱动库
│   └── 模块使用文档.txt           # K230 + 步进电机模块手册
├── Competition_PJ_car/           # 🚗 巡线竞速小车子系统
│   ├── main.c / empty.syscfg
│   ├── BSP/                      # （同构模块化 BSP）
│   ├── keil/  ti/
│   └── README.md
├── H题_车载平衡滚球运动控制系统.pdf   # 📄 竞赛题目
├── README.md                     # 本文档
└── LICENSE                       # MIT License
```

---

## 🚀 快速开始

### 环境准备

1. 安装 **Keil MDK uVision 5** 与 **MSPM0 SDK v2.02.00.05**
2. 安装 **TI SysConfig**（用于可视化外设配置）
3. 准备 **CMSIS-DAP / J-Link** 调试器

### 构建与烧录

```bash
# 1. 打开 Keil 工程
keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx

# 2. 选择目标芯片
#    TI MSPM0G3507 (ARMCLANG V6.21)

# 3. 一键编译 → 下载（F7 / F8）
#    或使用命令行构建：
UV4 -b "keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx" -o build.log
```

> 💡 外设配置修改：用 SysConfig 打开 `empty.syscfg`，重新生成代码后需同步更新 `ti_msp_dl_config.c/h`。

---

## 📚 文档

- 📄 [竞赛题目](./H题_车载平衡滚球运动控制系统.pdf)
- 📘 [K230 视觉 + 步进电机模块使用文档](./Competition_PJ_ball/模块使用文档.txt)
- 📖 [ball 子系统 README](./Competition_PJ_ball/README.md)
- 📖 [car 子系统 README](./Competition_PJ_car/README.md)

---

## 🏆 竞赛成果

<!-- TODO: 补充获奖情况（例：XX 赛区一等奖） -->

## 🎥 演示

<!-- TODO: 插入实物演示视频/动图链接 -->

---

## 📜 License

本项目代码基于 [MIT License](./LICENSE) 开源。  
TI 驱动库 (`ti/`) 遵循 TI 软件许可协议；K230 / 步进电机模块遵循各厂商许可。

**致谢**：TI MSPM0 SDK · Keil MDK · K230 · 电赛组委会

---

<div align="center">
  <sub>Made with ❤️ for 全国大学生电子设计竞赛 · Zqaq66</sub>
</div>
