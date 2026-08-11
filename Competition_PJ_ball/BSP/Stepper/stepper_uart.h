/**
 * @file  stepper_uart.h
 * @brief 步进电机 UART 驱动 (UART3, PA13=RX, PA14=TX)
 *
 * 移植自 Emm_V5.0 参考工程, 原作者: ZHANGDATOU
 * 适配 Stepper_Motor_INST (UART3, 115200 8N1)
 *
 * 依赖: SYSCFG_DL_Stepper_Motor_init() 已完成硬件初始化
 */

#ifndef __STEPPER_UART_H
#define __STEPPER_UART_H

#include "stepper_fifo.h"
#include "delay.h"

/* ---- 接收缓冲区 (供 Emm_V5 协议层读取) ---- */
extern __IO uint8_t  rxCmd[FIFO_SIZE];  /* 一帧接收数据 */
extern __IO uint8_t  rxCount;            /* 接收字节数 */

/* ---- API ---- */
void Stepper_Init(void);                          /* 硬件初始化: 禁用TX中断 + NVIC使能 */
void stepper_uart_getCmd(void);                   /* 从FIFO取出一帧数据 */
void stepper_uart_SendCmd(__IO uint8_t *cmd, uint8_t len);  /* 发送命令帧 */
void stepper_uart_SendByte(uint16_t data);        /* 发送单字节 */

#endif
