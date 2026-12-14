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


#define CPUCLK_FREQ                                                     32000000



/* Defines for Motor_PWM */
#define Motor_PWM_INST                                                     TIMA0
#define Motor_PWM_INST_IRQHandler                               TIMA0_IRQHandler
#define Motor_PWM_INST_INT_IRQN                                 (TIMA0_INT_IRQn)
#define Motor_PWM_INST_CLK_FREQ                                         32000000
/* GPIO defines for channel 0 */
#define GPIO_Motor_PWM_C0_PORT                                             GPIOA
#define GPIO_Motor_PWM_C0_PIN                                      DL_GPIO_PIN_0
#define GPIO_Motor_PWM_C0_IOMUX                                   (IOMUX_PINCM1)
#define GPIO_Motor_PWM_C0_IOMUX_FUNC                  IOMUX_PINCM1_PF_TIMA0_CCP0
#define GPIO_Motor_PWM_C0_IDX                                DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_Motor_PWM_C1_PORT                                             GPIOA
#define GPIO_Motor_PWM_C1_PIN                                     DL_GPIO_PIN_22
#define GPIO_Motor_PWM_C1_IOMUX                                  (IOMUX_PINCM47)
#define GPIO_Motor_PWM_C1_IOMUX_FUNC                 IOMUX_PINCM47_PF_TIMA0_CCP1
#define GPIO_Motor_PWM_C1_IDX                                DL_TIMER_CC_1_INDEX
/* GPIO defines for channel 2 */
#define GPIO_Motor_PWM_C2_PORT                                             GPIOA
#define GPIO_Motor_PWM_C2_PIN                                     DL_GPIO_PIN_15
#define GPIO_Motor_PWM_C2_IOMUX                                  (IOMUX_PINCM37)
#define GPIO_Motor_PWM_C2_IOMUX_FUNC                 IOMUX_PINCM37_PF_TIMA0_CCP2
#define GPIO_Motor_PWM_C2_IDX                                DL_TIMER_CC_2_INDEX
/* GPIO defines for channel 3 */
#define GPIO_Motor_PWM_C3_PORT                                             GPIOA
#define GPIO_Motor_PWM_C3_PIN                                     DL_GPIO_PIN_12
#define GPIO_Motor_PWM_C3_IOMUX                                  (IOMUX_PINCM34)
#define GPIO_Motor_PWM_C3_IOMUX_FUNC                 IOMUX_PINCM34_PF_TIMA0_CCP3
#define GPIO_Motor_PWM_C3_IDX                                DL_TIMER_CC_3_INDEX



/* Defines for Speed_Timer */
#define Speed_Timer_INST                                                 (TIMA1)
#define Speed_Timer_INST_IRQHandler                             TIMA1_IRQHandler
#define Speed_Timer_INST_INT_IRQN                               (TIMA1_INT_IRQn)
#define Speed_Timer_INST_LOAD_VALUE                                     (39999U)



/* Defines for Track_UART */
#define Track_UART_INST                                                    UART2
#define Track_UART_INST_FREQUENCY                                       32000000
#define Track_UART_INST_IRQHandler                              UART2_IRQHandler
#define Track_UART_INST_INT_IRQN                                  UART2_INT_IRQn
#define GPIO_Track_UART_RX_PORT                                            GPIOB
#define GPIO_Track_UART_TX_PORT                                            GPIOB
#define GPIO_Track_UART_RX_PIN                                    DL_GPIO_PIN_16
#define GPIO_Track_UART_TX_PIN                                    DL_GPIO_PIN_15
#define GPIO_Track_UART_IOMUX_RX                                 (IOMUX_PINCM33)
#define GPIO_Track_UART_IOMUX_TX                                 (IOMUX_PINCM32)
#define GPIO_Track_UART_IOMUX_RX_FUNC                  IOMUX_PINCM33_PF_UART2_RX
#define GPIO_Track_UART_IOMUX_TX_FUNC                  IOMUX_PINCM32_PF_UART2_TX
#define Track_UART_BAUD_RATE                                            (115200)
#define Track_UART_IBRD_32_MHZ_115200_BAUD                                  (17)
#define Track_UART_FBRD_32_MHZ_115200_BAUD                                  (23)




/* Defines for SPI_LCD */
#define SPI_LCD_INST                                                       SPI1
#define SPI_LCD_INST_IRQHandler                                 SPI1_IRQHandler
#define SPI_LCD_INST_INT_IRQN                                     SPI1_INT_IRQn
#define GPIO_SPI_LCD_PICO_PORT                                            GPIOB
#define GPIO_SPI_LCD_PICO_PIN                                     DL_GPIO_PIN_8
#define GPIO_SPI_LCD_IOMUX_PICO                                 (IOMUX_PINCM25)
#define GPIO_SPI_LCD_IOMUX_PICO_FUNC                 IOMUX_PINCM25_PF_SPI1_PICO
#define GPIO_SPI_LCD_POCI_PORT                                            GPIOA
#define GPIO_SPI_LCD_POCI_PIN                                    DL_GPIO_PIN_16
#define GPIO_SPI_LCD_IOMUX_POCI                                 (IOMUX_PINCM38)
#define GPIO_SPI_LCD_IOMUX_POCI_FUNC                 IOMUX_PINCM38_PF_SPI1_POCI
/* GPIO configuration for SPI_LCD */
#define GPIO_SPI_LCD_SCLK_PORT                                            GPIOB
#define GPIO_SPI_LCD_SCLK_PIN                                     DL_GPIO_PIN_9
#define GPIO_SPI_LCD_IOMUX_SCLK                                 (IOMUX_PINCM26)
#define GPIO_SPI_LCD_IOMUX_SCLK_FUNC                 IOMUX_PINCM26_PF_SPI1_SCLK
#define GPIO_SPI_LCD_CS0_PORT                                             GPIOA
#define GPIO_SPI_LCD_CS0_PIN                                      DL_GPIO_PIN_2
#define GPIO_SPI_LCD_IOMUX_CS0                                   (IOMUX_PINCM7)
#define GPIO_SPI_LCD_IOMUX_CS0_FUNC                    IOMUX_PINCM7_PF_SPI1_CS0



/* Port definition for Pin Group ENCODER_LEFT_A */
#define ENCODER_LEFT_A_PORT                                              (GPIOA)

/* Defines for PIN_0: GPIOA.8 with pinCMx 19 on package pin 54 */
// pins affected by this interrupt request:["PIN_0"]
#define ENCODER_LEFT_A_INT_IRQN                                 (GPIOA_INT_IRQn)
#define ENCODER_LEFT_A_INT_IIDX                 (DL_INTERRUPT_GROUP1_IIDX_GPIOA)
#define ENCODER_LEFT_A_PIN_0_IIDX                            (DL_GPIO_IIDX_DIO8)
#define ENCODER_LEFT_A_PIN_0_PIN                                 (DL_GPIO_PIN_8)
#define ENCODER_LEFT_A_PIN_0_IOMUX                               (IOMUX_PINCM19)
/* Port definition for Pin Group ENCODER_LEFT_B */
#define ENCODER_LEFT_B_PORT                                              (GPIOA)

/* Defines for PIN_1: GPIOA.9 with pinCMx 20 on package pin 55 */
#define ENCODER_LEFT_B_PIN_1_PIN                                 (DL_GPIO_PIN_9)
#define ENCODER_LEFT_B_PIN_1_IOMUX                               (IOMUX_PINCM20)
/* Port definition for Pin Group ENCODER_RIGHT_A */
#define ENCODER_RIGHT_A_PORT                                             (GPIOB)

/* Defines for PIN_2: GPIOB.27 with pinCMx 58 on package pin 29 */
// pins affected by this interrupt request:["PIN_2"]
#define ENCODER_RIGHT_A_INT_IRQN                                (GPIOB_INT_IRQn)
#define ENCODER_RIGHT_A_INT_IIDX                (DL_INTERRUPT_GROUP1_IIDX_GPIOB)
#define ENCODER_RIGHT_A_PIN_2_IIDX                          (DL_GPIO_IIDX_DIO27)
#define ENCODER_RIGHT_A_PIN_2_PIN                               (DL_GPIO_PIN_27)
#define ENCODER_RIGHT_A_PIN_2_IOMUX                              (IOMUX_PINCM58)
/* Port definition for Pin Group ENCODER_RIGHT_B */
#define ENCODER_RIGHT_B_PORT                                             (GPIOA)

/* Defines for PIN_3: GPIOA.29 with pinCMx 4 on package pin 36 */
#define ENCODER_RIGHT_B_PIN_3_PIN                               (DL_GPIO_PIN_29)
#define ENCODER_RIGHT_B_PIN_3_IOMUX                               (IOMUX_PINCM4)
/* Port definition for Pin Group KEYS */
#define KEYS_PORT                                                        (GPIOB)

/* Defines for KEY4: GPIOB.13 with pinCMx 30 on package pin 1 */
#define KEYS_KEY4_PIN                                           (DL_GPIO_PIN_13)
#define KEYS_KEY4_IOMUX                                          (IOMUX_PINCM30)
/* Port definition for Pin Group MAGNET */
#define MAGNET_PORT                                                      (GPIOA)

/* Defines for CTRL: GPIOA.28 with pinCMx 3 on package pin 35 */
#define MAGNET_CTRL_PIN                                         (DL_GPIO_PIN_28)
#define MAGNET_CTRL_IOMUX                                         (IOMUX_PINCM3)
/* Port definition for Pin Group LCD */
#define LCD_PORT                                                         (GPIOB)

/* Defines for RES: GPIOB.10 with pinCMx 27 on package pin 62 */
#define LCD_RES_PIN                                             (DL_GPIO_PIN_10)
#define LCD_RES_IOMUX                                            (IOMUX_PINCM27)
/* Defines for DC: GPIOB.11 with pinCMx 28 on package pin 63 */
#define LCD_DC_PIN                                              (DL_GPIO_PIN_11)
#define LCD_DC_IOMUX                                             (IOMUX_PINCM28)
/* Defines for CS: GPIOB.14 with pinCMx 31 on package pin 2 */
#define LCD_CS_PIN                                              (DL_GPIO_PIN_14)
#define LCD_CS_IOMUX                                             (IOMUX_PINCM31)
/* Defines for BLK: GPIOB.26 with pinCMx 57 on package pin 28 */
#define LCD_BLK_PIN                                             (DL_GPIO_PIN_26)
#define LCD_BLK_IOMUX                                            (IOMUX_PINCM57)
/* Port definition for Pin Group ICM_B */
#define ICM_B_PORT                                                       (GPIOB)

/* Defines for ICM_CS: GPIOB.7 with pinCMx 24 on package pin 59 */
#define ICM_B_ICM_CS_PIN                                         (DL_GPIO_PIN_7)
#define ICM_B_ICM_CS_IOMUX                                       (IOMUX_PINCM24)
/* Defines for ICM_SDI: GPIOB.17 with pinCMx 43 on package pin 14 */
#define ICM_B_ICM_SDI_PIN                                       (DL_GPIO_PIN_17)
#define ICM_B_ICM_SDI_IOMUX                                      (IOMUX_PINCM43)
/* Defines for ICM_SPC: GPIOB.18 with pinCMx 44 on package pin 15 */
#define ICM_B_ICM_SPC_PIN                                       (DL_GPIO_PIN_18)
#define ICM_B_ICM_SPC_IOMUX                                      (IOMUX_PINCM44)
/* Port definition for Pin Group ICM_A */
#define ICM_A_PORT                                                       (GPIOA)

/* Defines for ICM_SDO: GPIOA.13 with pinCMx 35 on package pin 6 */
#define ICM_A_ICM_SDO_PIN                                       (DL_GPIO_PIN_13)
#define ICM_A_ICM_SDO_IOMUX                                      (IOMUX_PINCM35)
/* Defines for ICM_INT1: GPIOA.17 with pinCMx 39 on package pin 10 */
#define ICM_A_ICM_INT1_PIN                                      (DL_GPIO_PIN_17)
#define ICM_A_ICM_INT1_IOMUX                                     (IOMUX_PINCM39)
/* Defines for KEY1: GPIOB.20 with pinCMx 48 on package pin 19 */
#define KEYS_KEY1_PIN                                           (DL_GPIO_PIN_20)
#define KEYS_KEY1_IOMUX                                          (IOMUX_PINCM48)
/* Defines for KEY2: GPIOB.21 with pinCMx 49 on package pin 20 */
#define KEYS_KEY2_PIN                                           (DL_GPIO_PIN_21)
#define KEYS_KEY2_IOMUX                                          (IOMUX_PINCM49)
/* Defines for KEY3: GPIOB.12 with pinCMx 29 on package pin 64 */
#define KEYS_KEY3_PIN                                           (DL_GPIO_PIN_12)
#define KEYS_KEY3_IOMUX                                          (IOMUX_PINCM29)
/* Port definition for Pin Group SIGNALS */
#define SIGNALS_PORT                                                     (GPIOB)

/* Defines for BUZZER: GPIOB.0 with pinCMx 12 on package pin 47 */
#define SIGNALS_BUZZER_PIN                                       (DL_GPIO_PIN_0)
#define SIGNALS_BUZZER_IOMUX                                     (IOMUX_PINCM12)
/* Defines for LED: GPIOB.22 with pinCMx 50 on package pin 21 */
#define SIGNALS_LED_PIN                                         (DL_GPIO_PIN_22)
#define SIGNALS_LED_IOMUX                                        (IOMUX_PINCM50)

/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_Motor_PWM_init(void);
void SYSCFG_DL_Speed_Timer_init(void);
void SYSCFG_DL_Track_UART_init(void);
void SYSCFG_DL_SPI_LCD_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
