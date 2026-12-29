#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32u5xx_hal.h"

/* 0 = PWR_LDO_SUPPLY (safe default), 1 = PWR_SMPS_SUPPLY (when L201 populated) */
#ifndef DMC_USE_SMPS_SUPPLY
#define DMC_USE_SMPS_SUPPLY     0
#endif

/* 0 = UART4 normal PC10 TX / PC11 RX, 1 = swap TX/RX in hardware CR2 */
#ifndef DMC_VCP_SWAP_TXRX
#define DMC_VCP_SWAP_TXRX       0
#endif

/* Dual DRV8411A H-Bridge (TIM3 CH1..CH4 @ 40 kHz, AF2) */
#define M1_IN1_GPIO_Port        GPIOC
#define M1_IN1_Pin              GPIO_PIN_6
#define M1_IN2_GPIO_Port        GPIOC
#define M1_IN2_Pin              GPIO_PIN_7
#define M2_IN1_GPIO_Port        GPIOC
#define M2_IN1_Pin              GPIO_PIN_8
#define M2_IN2_GPIO_Port        GPIOC
#define M2_IN2_Pin              GPIO_PIN_9
#define M12_NFAULT_GPIO_Port    GPIOG
#define M12_NFAULT_Pin          GPIO_PIN_7

/* Power/Enable Rails */
#define DA_5V_EN_GPIO_Port      GPIOH
#define DA_5V_EN_Pin            GPIO_PIN_1
#define DA_3V3_EN_GPIO_Port     GPIOF
#define DA_3V3_EN_Pin           GPIO_PIN_13
#define OP_EN1_GPIO_Port        GPIOA
#define OP_EN1_Pin              GPIO_PIN_3
#define OP_EN2_GPIO_Port        GPIOD
#define OP_EN2_Pin              GPIO_PIN_10
#define DA1_EN_GPIO_Port        GPIOG
#define DA1_EN_Pin              GPIO_PIN_0
#define DA2_EN_GPIO_Port        GPIOE
#define DA2_EN_Pin              GPIO_PIN_9

/* VCP UART4 */
#define VCP_UART_GPIO_Port      GPIOC
#define VCP_PC10_Pin            GPIO_PIN_10
#define VCP_PC11_Pin            GPIO_PIN_11

/* PWM scale */
#define PWM_PERIOD_TICKS        3999U   /* 160 MHz / 4000 = 40 kHz */

void Error_Handler(void);
void VCP_ISR_PushByte(uint8_t b);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
