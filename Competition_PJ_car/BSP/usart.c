/*===========================================================================
 * UART3 Track 驱动 - 14字节定长包接收
 *===========================================================================*/

#include "usart.h"
#include "timer.h"

#define PKT_LEN     28
#define PKT_HEADER  0xAA
#define PKT_TAIL    0x66
#define TIMEOUT_MS  50


uint8_t  recv_buff[PKT_LEN] = {0};
uint8_t  recv_flag = 0;
uint16_t recv_length = 0;
uint16_t num = 0;
uint8_t track_rx_state=0;

static uint32_t last_rx_tick = 0;
static uint8_t  synced = 0;

void USART_SendByte(uint8_t data);


void Track_INST_IRQHandler(void)
{
    switch( DL_UART_getPendingInterrupt(Track_INST) )
    {
		uint8_t rxdata;
        case DL_UART_IIDX_RX://如果是接收中断
            //接发送过来的数据保存在变量中
            rxdata = DL_UART_Main_receiveData(Track_INST);
		
			if(track_rx_state==0)
			{
				if(rxdata==0xAA)
				{
					track_rx_state=1;
				}
			}
			else if(track_rx_state==1)
			{
				if(rxdata==0x55)
				{
					track_rx_state=2;
				}
			}
			else if(track_rx_state==2)
			{
				recv_buff[recv_length++]=rxdata;
				if(recv_length==11)
				{
					track_rx_state=3;
				}
			}
			else if(track_rx_state==3)
			{
				if(rxdata==0x66)
				{
					recv_flag=1;
					track_rx_state=0;
				}
			}

            //将保存的数据再发送出去
            //USART_SendByte(rxdata);
			
            break;

        default://其他的串口中断
            break;
    }
}

void USART_Init(void)
{
    /* PA21 (Track TX) 输出使能 */
    DL_GPIO_enableOutput(GPIO_Track_TX_PORT, GPIO_Track_TX_PIN);

    /* PB18 (Track RX) 内部上拉 (直接RMW, 保留SysConfig的外设功能) */
    IOMUX->SECCFG.PINCM[GPIO_Track_IOMUX_RX] |= (uint32_t)DL_GPIO_RESISTOR_PULL_UP;

    /* 禁 TX 中断 (SysConfig 同时开了 RX+TX, TX 中断会狂触发) */
    DL_UART_Main_disableInterrupt(Track_INST, DL_UART_MAIN_INTERRUPT_TX);
    NVIC_ClearPendingIRQ(Track_INST_INT_IRQN);
    NVIC_EnableIRQ(Track_INST_INT_IRQN);
}

void USART_SendByte(uint8_t data)
{
    while (DL_UART_isBusy(Track_INST) == true);
    DL_UART_Main_transmitData(Track_INST, data);
}

void USART_SendString(const char *str)
{
    while (*str) USART_SendByte(*str++);
}

void USART_SendBuf(uint8_t *buf, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++)
        USART_SendByte(buf[i]);
}




