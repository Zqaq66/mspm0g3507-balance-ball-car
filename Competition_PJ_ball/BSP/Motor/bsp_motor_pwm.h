#ifndef __BSP_MOTOR_PWM_H__
#define __BSP_MOTOR_PWM_H__

#include "ti_msp_dl_config.h"

#define MOTOR_LEFT   0
#define MOTOR_RIGHT  1



void Motor_PWM_Init(void);
void Motor_PWM_Stop(void);
void Encoder_Init(void);
void Motor_SetSpeed(uint8_t motor_id, int16_t speed);
int32_t Motor_ReadEncoder(uint8_t motor_id);

#endif
