/**
 * @file  stepper_uart.c
 * @brief 步进电机 UART 驱动 (完全参照例程, 仅 UART_0 → Stepper_Motor)
 *
 * 移植自 Emm_V5.0 参考工程, 原作者: ZHANGDATOU
 */

#include "stepper_uart.h"

__IO uint8_t rxCmd[FIFO_SIZE] = {0};
__IO uint8_t rxCount = 0;

/**
 * @brief   硬件初始化 (参照例程 empty.c main)
 */
void Stepper_Init(void)
{
	NVIC_ClearPendingIRQ(Stepper_Motor_INST_INT_IRQN);
	NVIC_EnableIRQ(Stepper_Motor_INST_INT_IRQN);
}

/**
 * @brief   UART3 接收中断
 */
void Stepper_Motor_INST_IRQHandler(void)
{
	if(DL_UART_getPendingInterrupt(Stepper_Motor_INST) == DL_UART_IIDX_RX)
	{
		fifo_enQueue((uint8_t)DL_UART_Main_receiveData(Stepper_Motor_INST));
	}

	DL_UART_clearInterruptStatus(Stepper_Motor_INST, DL_UART_IIDX_RX);
}

/**
 * @brief   读取 FIFO 中所有数据
 */
void stepper_uart_getCmd(void)
{
	__IO uint16_t i = 0;

	rxCount = fifo_queueLength();
	for(i=0; i < rxCount; i++) { rxCmd[i] = fifo_deQueue(); }
}

/**
 * @brief   发送命令帧
 */
void stepper_uart_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
	__IO uint8_t i = 0;

	for(i=0; i < len; i++) { stepper_uart_SendByte(cmd[i]); }
}

/**
 * @brief   发送单字节 (带超时保护)
 */
void stepper_uart_SendByte(uint16_t data)
{
	__IO uint16_t t0 = 0;

	while(DL_UART_isBusy(Stepper_Motor_INST) == true)
	{
		++t0; if(t0 > 8000)	{	return; }
	}

	DL_UART_Main_transmitData(Stepper_Motor_INST, data);
}
