/**
 * @file  stepper_fifo.c
 * @brief FIFO 环形缓冲区实现
 *
 * 移植自 Emm_V5.0 参考工程, 原作者: ZHANGDATOU
 * 适配: uint16_t → uint8_t, 简化命名
 */

#include "stepper_fifo.h"

__IO FIFO_t rxFIFO = {0};

/**
 * @brief  初始化队列
 */
void fifo_initQueue(void)
{
	rxFIFO.ptrRead  = 0;
	rxFIFO.ptrWrite = 0;
}

/**
 * @brief  入队 (ISR 调用, 推入一字节)
 */
void fifo_enQueue(uint8_t data)
{
	rxFIFO.buffer[rxFIFO.ptrWrite] = data;

	++rxFIFO.ptrWrite;

	if (rxFIFO.ptrWrite >= FIFO_SIZE) {
		rxFIFO.ptrWrite = 0;
	}
}

/**
 * @brief  出队 (主循环调用, 弹出一字节)
 */
uint8_t fifo_deQueue(void)
{
	uint8_t element = 0;

	element = rxFIFO.buffer[rxFIFO.ptrRead];

	++rxFIFO.ptrRead;

	if (rxFIFO.ptrRead >= FIFO_SIZE) {
		rxFIFO.ptrRead = 0;
	}

	return element;
}

/**
 * @brief  判断空队列
 */
bool fifo_isEmpty(void)
{
	return (rxFIFO.ptrRead == rxFIFO.ptrWrite);
}

/**
 * @brief  获取队列中字节数
 */
uint16_t fifo_queueLength(void)
{
	if (rxFIFO.ptrRead <= rxFIFO.ptrWrite) {
		return (rxFIFO.ptrWrite - rxFIFO.ptrRead);
	} else {
		return (FIFO_SIZE - rxFIFO.ptrRead + rxFIFO.ptrWrite);
	}
}
