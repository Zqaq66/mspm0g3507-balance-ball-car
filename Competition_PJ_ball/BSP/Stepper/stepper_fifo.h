/**
 * @file  stepper_fifo.h
 * @brief FIFO 环形缓冲区 (步进电机串口接收用)
 *
 * 移植自 Emm_V5.0 参考工程, 原作者: ZHANGDATOU
 * 适配为 uint8_t 元素 + Stepper_Motor UART3 使用
 */

#ifndef __STEPPER_FIFO_H
#define __STEPPER_FIFO_H

#include "ti_msp_dl_config.h"

#define FIFO_SIZE   128

typedef struct {
	uint8_t  buffer[FIFO_SIZE];
	__IO uint8_t ptrWrite;
	__IO uint8_t ptrRead;
} FIFO_t;

extern __IO FIFO_t rxFIFO;

void fifo_initQueue(void);
void fifo_enQueue(uint8_t data);
uint8_t fifo_deQueue(void);
bool fifo_isEmpty(void);
uint16_t fifo_queueLength(void);

#endif
