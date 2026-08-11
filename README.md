# mspm0g3507-balance-ball-car

🏆 **电赛 H 题「车载平衡滚球运动控制系统」** — 基于 TI MSPM0G3507 (Cortex-M0+) 的嵌入式竞赛项目。

## 项目组成

| 目录 | 说明 |
|------|------|
| `Competition_PJ_ball/` | 滚球控制子系统：K230 视觉模块追踪钢球 + Emm_V5 步进电机闭环控制 + 巡线竞速 |
| `Competition_PJ_car/` | 智能巡线竞速小车：八路灰度巡线 + IMU 精准转向 + PID 电机控制 |
| `H题_车载平衡滚球运动控制系统.pdf` | 竞赛题目 |

## 硬件平台

- **MCU**: TI MSPM0G3507 (ARM Cortex-M0+, 80MHz, 128KB Flash / 64KB SRAM)
- **视觉**: K230 视觉模块 (Camera UART, 钢球追踪)
- **电机**: Emm_V5 步进电机驱动 (闭环步进控制) + 直流电机 (PID 控制)
- **传感器**: 八路灰度传感器 (巡线)、IMU (姿态/转向)、编码器
- **显示**: LCD 屏

## 开发环境

| 工具 | 版本 |
|------|------|
| IDE | Keil MDK uVision 5 (ARMCLANG V6.21) |
| SDK | MSPM0 SDK v2.02.00.05 |
| 代码生成 | TI SysConfig |
| 调试器 | CMSIS-DAP / J-Link (SWD) |
| 构建 | 裸机 + 协作式任务调度器 (BSP/Task) |

## 目录结构

```
mspm0g3507-balance-ball-car/
├── Competition_PJ_ball/      # 滚球控制子系统
│   ├── main.c                # 主入口（任务函数和回调）
│   ├── empty.syscfg          # SysConfig 外设配置
│   ├── BSP/                  # 板级支持包（任务调度器/定时器/延时/外设驱动）
│   ├── keil/                 # Keil 工程文件
│   ├── ti/                   # TI MSPM0 SDK 驱动库
│   └── 模块使用文档.txt       # K230 视觉 + 步进电机模块文档
├── Competition_PJ_car/       # 巡线竞速小车子系统
│   ├── main.c
│   ├── empty.syscfg
│   ├── BSP/
│   ├── keil/
│   └── ti/
└── H题_车载平衡滚球运动控制系统.pdf
```

## License

MIT License（详见各子项目内 `User_Code`/`BSP` 及仓库 LICENSE 文件；TI SDK 驱动库遵循 TI 自身许可）。
