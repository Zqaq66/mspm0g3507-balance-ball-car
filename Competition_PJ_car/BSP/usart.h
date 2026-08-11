#ifndef __USART_H__
#define __USART_H__

#include "ti_msp_dl_config.h"
#include "stdio.h"

extern uint16_t num;
extern uint8_t  recv_buff[28];
extern uint8_t  recv_flag ;
extern uint16_t recv_length;

void USART_Init(void);
void USART_SendByte(uint8_t data);
void USART_SendString(const char *str);
void USART_SendBuf(uint8_t *buf, uint16_t len);

#endif
