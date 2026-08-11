/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)



#define CPUCLK_FREQ                                                     80000000



/* Defines for BUZZER */
#define BUZZER_INST                                                        TIMA0
#define BUZZER_INST_IRQHandler                                  TIMA0_IRQHandler
#define BUZZER_INST_INT_IRQN                                    (TIMA0_INT_IRQn)
#define BUZZER_INST_CLK_FREQ                                             2500000
/* GPIO defines for channel 3 */
#define GPIO_BUZZER_C3_PORT                                                GPIOB
#define GPIO_BUZZER_C3_PIN                                        DL_GPIO_PIN_24
#define GPIO_BUZZER_C3_IOMUX                                     (IOMUX_PINCM52)
#define GPIO_BUZZER_C3_IOMUX_FUNC                    IOMUX_PINCM52_PF_TIMA0_CCP3
#define GPIO_BUZZER_C3_IDX                                   DL_TIMER_CC_3_INDEX

/* Defines for Motor */
#define Motor_INST                                                         TIMA1
#define Motor_INST_IRQHandler                                   TIMA1_IRQHandler
#define Motor_INST_INT_IRQN                                     (TIMA1_INT_IRQn)
#define Motor_INST_CLK_FREQ                                              1000000
/* GPIO defines for channel 0 */
#define GPIO_Motor_C0_PORT                                                 GPIOB
#define GPIO_Motor_C0_PIN                                         DL_GPIO_PIN_17
#define GPIO_Motor_C0_IOMUX                                      (IOMUX_PINCM43)
#define GPIO_Motor_C0_IOMUX_FUNC                     IOMUX_PINCM43_PF_TIMA1_CCP0
#define GPIO_Motor_C0_IDX                                    DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_Motor_C1_PORT                                                 GPIOB
#define GPIO_Motor_C1_PIN                                         DL_GPIO_PIN_27
#define GPIO_Motor_C1_IOMUX                                      (IOMUX_PINCM58)
#define GPIO_Motor_C1_IOMUX_FUNC                     IOMUX_PINCM58_PF_TIMA1_CCP1
#define GPIO_Motor_C1_IDX                                    DL_TIMER_CC_1_INDEX



/* Defines for TIMER_0 */
#define TIMER_0_INST                                                     (TIMG0)
#define TIMER_0_INST_IRQHandler                                 TIMG0_IRQHandler
#define TIMER_0_INST_INT_IRQN                                   (TIMG0_INT_IRQn)
#define TIMER_0_INST_LOAD_VALUE                                          (4999U)




/* Defines for Sensor */
#define Sensor_INST                                                         I2C1
#define Sensor_INST_IRQHandler                                   I2C1_IRQHandler
#define Sensor_INST_INT_IRQN                                       I2C1_INT_IRQn
#define Sensor_BUS_SPEED_HZ                                               400000
#define GPIO_Sensor_SDA_PORT                                               GPIOA
#define GPIO_Sensor_SDA_PIN                                       DL_GPIO_PIN_16
#define GPIO_Sensor_IOMUX_SDA                                    (IOMUX_PINCM38)
#define GPIO_Sensor_IOMUX_SDA_FUNC                     IOMUX_PINCM38_PF_I2C1_SDA
#define GPIO_Sensor_SCL_PORT                                               GPIOA
#define GPIO_Sensor_SCL_PIN                                       DL_GPIO_PIN_15
#define GPIO_Sensor_IOMUX_SCL                                    (IOMUX_PINCM37)
#define GPIO_Sensor_IOMUX_SCL_FUNC                     IOMUX_PINCM37_PF_I2C1_SCL


/* Defines for IMU */
#define IMU_INST                                                           UART1
#define IMU_INST_FREQUENCY                                              40000000
#define IMU_INST_IRQHandler                                     UART1_IRQHandler
#define IMU_INST_INT_IRQN                                         UART1_INT_IRQn
#define GPIO_IMU_RX_PORT                                                   GPIOA
#define GPIO_IMU_TX_PORT                                                   GPIOA
#define GPIO_IMU_RX_PIN                                            DL_GPIO_PIN_9
#define GPIO_IMU_TX_PIN                                            DL_GPIO_PIN_8
#define GPIO_IMU_IOMUX_RX                                        (IOMUX_PINCM20)
#define GPIO_IMU_IOMUX_TX                                        (IOMUX_PINCM19)
#define GPIO_IMU_IOMUX_RX_FUNC                         IOMUX_PINCM20_PF_UART1_RX
#define GPIO_IMU_IOMUX_TX_FUNC                         IOMUX_PINCM19_PF_UART1_TX
#define IMU_BAUD_RATE                                                   (115200)
#define IMU_IBRD_40_MHZ_115200_BAUD                                         (21)
#define IMU_FBRD_40_MHZ_115200_BAUD                                         (45)
/* Defines for Track */
#define Track_INST                                                         UART2
#define Track_INST_FREQUENCY                                            40000000
#define Track_INST_IRQHandler                                   UART2_IRQHandler
#define Track_INST_INT_IRQN                                       UART2_INT_IRQn
#define GPIO_Track_RX_PORT                                                 GPIOB
#define GPIO_Track_TX_PORT                                                 GPIOA
#define GPIO_Track_RX_PIN                                         DL_GPIO_PIN_18
#define GPIO_Track_TX_PIN                                         DL_GPIO_PIN_21
#define GPIO_Track_IOMUX_RX                                      (IOMUX_PINCM44)
#define GPIO_Track_IOMUX_TX                                      (IOMUX_PINCM46)
#define GPIO_Track_IOMUX_RX_FUNC                       IOMUX_PINCM44_PF_UART2_RX
#define GPIO_Track_IOMUX_TX_FUNC                       IOMUX_PINCM46_PF_UART2_TX
#define Track_BAUD_RATE                                                 (115200)
#define Track_IBRD_40_MHZ_115200_BAUD                                       (21)
#define Track_FBRD_40_MHZ_115200_BAUD                                       (45)
/* Defines for CAMERA */
#define CAMERA_INST                                                        UART0
#define CAMERA_INST_FREQUENCY                                           40000000
#define CAMERA_INST_IRQHandler                                  UART0_IRQHandler
#define CAMERA_INST_INT_IRQN                                      UART0_INT_IRQn
#define GPIO_CAMERA_RX_PORT                                                GPIOA
#define GPIO_CAMERA_TX_PORT                                                GPIOA
#define GPIO_CAMERA_RX_PIN                                         DL_GPIO_PIN_1
#define GPIO_CAMERA_TX_PIN                                         DL_GPIO_PIN_0
#define GPIO_CAMERA_IOMUX_RX                                      (IOMUX_PINCM2)
#define GPIO_CAMERA_IOMUX_TX                                      (IOMUX_PINCM1)
#define GPIO_CAMERA_IOMUX_RX_FUNC                       IOMUX_PINCM2_PF_UART0_RX
#define GPIO_CAMERA_IOMUX_TX_FUNC                       IOMUX_PINCM1_PF_UART0_TX
#define CAMERA_BAUD_RATE                                                (115200)
#define CAMERA_IBRD_40_MHZ_115200_BAUD                                      (21)
#define CAMERA_FBRD_40_MHZ_115200_BAUD                                      (45)
/* Defines for Stepper_Motor */
#define Stepper_Motor_INST                                                 UART3
#define Stepper_Motor_INST_FREQUENCY                                    80000000
#define Stepper_Motor_INST_IRQHandler                           UART3_IRQHandler
#define Stepper_Motor_INST_INT_IRQN                               UART3_INT_IRQn
#define GPIO_Stepper_Motor_RX_PORT                                         GPIOA
#define GPIO_Stepper_Motor_TX_PORT                                         GPIOA
#define GPIO_Stepper_Motor_RX_PIN                                 DL_GPIO_PIN_25
#define GPIO_Stepper_Motor_TX_PIN                                 DL_GPIO_PIN_14
#define GPIO_Stepper_Motor_IOMUX_RX                              (IOMUX_PINCM55)
#define GPIO_Stepper_Motor_IOMUX_TX                              (IOMUX_PINCM36)
#define GPIO_Stepper_Motor_IOMUX_RX_FUNC               IOMUX_PINCM55_PF_UART3_RX
#define GPIO_Stepper_Motor_IOMUX_TX_FUNC               IOMUX_PINCM36_PF_UART3_TX
#define Stepper_Motor_BAUD_RATE                                         (115200)
#define Stepper_Motor_IBRD_80_MHZ_115200_BAUD                               (43)
#define Stepper_Motor_FBRD_80_MHZ_115200_BAUD                               (26)




/* Defines for LCD_DATA */
#define LCD_DATA_INST                                                      SPI1
#define LCD_DATA_INST_IRQHandler                                SPI1_IRQHandler
#define LCD_DATA_INST_INT_IRQN                                    SPI1_INT_IRQn
#define GPIO_LCD_DATA_PICO_PORT                                           GPIOB
#define GPIO_LCD_DATA_PICO_PIN                                    DL_GPIO_PIN_8
#define GPIO_LCD_DATA_IOMUX_PICO                                (IOMUX_PINCM25)
#define GPIO_LCD_DATA_IOMUX_PICO_FUNC                IOMUX_PINCM25_PF_SPI1_PICO
#define GPIO_LCD_DATA_POCI_PORT                                           GPIOB
#define GPIO_LCD_DATA_POCI_PIN                                    DL_GPIO_PIN_7
#define GPIO_LCD_DATA_IOMUX_POCI                                (IOMUX_PINCM24)
#define GPIO_LCD_DATA_IOMUX_POCI_FUNC                IOMUX_PINCM24_PF_SPI1_POCI
/* GPIO configuration for LCD_DATA */
#define GPIO_LCD_DATA_SCLK_PORT                                           GPIOB
#define GPIO_LCD_DATA_SCLK_PIN                                    DL_GPIO_PIN_9
#define GPIO_LCD_DATA_IOMUX_SCLK                                (IOMUX_PINCM26)
#define GPIO_LCD_DATA_IOMUX_SCLK_FUNC                IOMUX_PINCM26_PF_SPI1_SCLK



/* Port definition for Pin Group LED */
#define LED_PORT                                                         (GPIOB)

/* Defines for D1: GPIOB.22 with pinCMx 50 on package pin 21 */
#define LED_D1_PIN                                              (DL_GPIO_PIN_22)
#define LED_D1_IOMUX                                             (IOMUX_PINCM50)
/* Defines for K1: GPIOA.18 with pinCMx 40 on package pin 11 */
#define KEY_K1_PORT                                                      (GPIOA)
#define KEY_K1_PIN                                              (DL_GPIO_PIN_18)
#define KEY_K1_IOMUX                                             (IOMUX_PINCM40)
/* Defines for K2: GPIOA.7 with pinCMx 14 on package pin 49 */
#define KEY_K2_PORT                                                      (GPIOA)
#define KEY_K2_PIN                                               (DL_GPIO_PIN_7)
#define KEY_K2_IOMUX                                             (IOMUX_PINCM14)
/* Defines for K3: GPIOB.21 with pinCMx 49 on package pin 20 */
#define KEY_K3_PORT                                                      (GPIOB)
#define KEY_K3_PIN                                              (DL_GPIO_PIN_21)
#define KEY_K3_IOMUX                                             (IOMUX_PINCM49)
/* Defines for K4: GPIOA.23 with pinCMx 53 on package pin 24 */
#define KEY_K4_PORT                                                      (GPIOA)
#define KEY_K4_PIN                                              (DL_GPIO_PIN_23)
#define KEY_K4_IOMUX                                             (IOMUX_PINCM53)
/* Defines for AIN2: GPIOA.11 with pinCMx 22 on package pin 57 */
#define MDIR_AIN2_PORT                                                   (GPIOA)
#define MDIR_AIN2_PIN                                           (DL_GPIO_PIN_11)
#define MDIR_AIN2_IOMUX                                          (IOMUX_PINCM22)
/* Defines for BIN2: GPIOB.5 with pinCMx 18 on package pin 53 */
#define MDIR_BIN2_PORT                                                   (GPIOB)
#define MDIR_BIN2_PIN                                            (DL_GPIO_PIN_5)
#define MDIR_BIN2_IOMUX                                          (IOMUX_PINCM18)
/* Defines for AIN1: GPIOB.13 with pinCMx 30 on package pin 1 */
#define MDIR_AIN1_PORT                                                   (GPIOB)
#define MDIR_AIN1_PIN                                           (DL_GPIO_PIN_13)
#define MDIR_AIN1_IOMUX                                          (IOMUX_PINCM30)
/* Defines for BIN1: GPIOB.4 with pinCMx 17 on package pin 52 */
#define MDIR_BIN1_PORT                                                   (GPIOB)
#define MDIR_BIN1_PIN                                            (DL_GPIO_PIN_4)
#define MDIR_BIN1_IOMUX                                          (IOMUX_PINCM17)
/* Port definition for Pin Group MENC */
#define MENC_PORT                                                        (GPIOB)

/* Defines for EL_A: GPIOB.0 with pinCMx 12 on package pin 47 */
// pins affected by this interrupt request:["EL_A","ER_A","EL_B","ER_B"]
#define MENC_INT_IRQN                                           (GPIOB_INT_IRQn)
#define MENC_INT_IIDX                           (DL_INTERRUPT_GROUP1_IIDX_GPIOB)
#define MENC_EL_A_IIDX                                       (DL_GPIO_IIDX_DIO0)
#define MENC_EL_A_PIN                                            (DL_GPIO_PIN_0)
#define MENC_EL_A_IOMUX                                          (IOMUX_PINCM12)
/* Defines for ER_A: GPIOB.2 with pinCMx 15 on package pin 50 */
#define MENC_ER_A_IIDX                                       (DL_GPIO_IIDX_DIO2)
#define MENC_ER_A_PIN                                            (DL_GPIO_PIN_2)
#define MENC_ER_A_IOMUX                                          (IOMUX_PINCM15)
/* Defines for EL_B: GPIOB.1 with pinCMx 13 on package pin 48 */
#define MENC_EL_B_IIDX                                       (DL_GPIO_IIDX_DIO1)
#define MENC_EL_B_PIN                                            (DL_GPIO_PIN_1)
#define MENC_EL_B_IOMUX                                          (IOMUX_PINCM13)
/* Defines for ER_B: GPIOB.3 with pinCMx 16 on package pin 51 */
#define MENC_ER_B_IIDX                                       (DL_GPIO_IIDX_DIO3)
#define MENC_ER_B_PIN                                            (DL_GPIO_PIN_3)
#define MENC_ER_B_IOMUX                                          (IOMUX_PINCM16)
/* Port definition for Pin Group LCD */
#define LCD_PORT                                                         (GPIOB)

/* Defines for LCD_RES: GPIOB.10 with pinCMx 27 on package pin 62 */
#define LCD_LCD_RES_PIN                                         (DL_GPIO_PIN_10)
#define LCD_LCD_RES_IOMUX                                        (IOMUX_PINCM27)
/* Defines for LCD_DC: GPIOB.11 with pinCMx 28 on package pin 63 */
#define LCD_LCD_DC_PIN                                          (DL_GPIO_PIN_11)
#define LCD_LCD_DC_IOMUX                                         (IOMUX_PINCM28)
/* Defines for LCD_CS: GPIOB.14 with pinCMx 31 on package pin 2 */
#define LCD_LCD_CS_PIN                                          (DL_GPIO_PIN_14)
#define LCD_LCD_CS_IOMUX                                         (IOMUX_PINCM31)
/* Defines for BLK: GPIOB.26 with pinCMx 57 on package pin 28 */
#define LCD_BLK_PIN                                             (DL_GPIO_PIN_26)
#define LCD_BLK_IOMUX                                            (IOMUX_PINCM57)



/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_BUZZER_init(void);
void SYSCFG_DL_Motor_init(void);
void SYSCFG_DL_TIMER_0_init(void);
void SYSCFG_DL_Sensor_init(void);
void SYSCFG_DL_IMU_init(void);
void SYSCFG_DL_Track_init(void);
void SYSCFG_DL_CAMERA_init(void);
void SYSCFG_DL_Stepper_Motor_init(void);
void SYSCFG_DL_LCD_DATA_init(void);

void SYSCFG_DL_SYSTICK_init(void);

bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
