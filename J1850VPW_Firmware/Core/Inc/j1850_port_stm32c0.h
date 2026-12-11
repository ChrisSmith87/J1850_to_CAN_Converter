/**
 * @file    j1850_port_stm32c0.h
 * @brief   STM32C0 glue for the J1850 VPW core (TIM14 timebase + PB4 EXTI).
 */
#ifndef J1850_PORT_STM32C0_H
#define J1850_PORT_STM32C0_H

#include "j1850vpw.h"

#ifdef __cplusplus
extern "C" {
#endif

/** The one J1850 bus instance. */
extern J1850 j1850bus;

/** Call once after MX_GPIO_Init(), MX_TIM14_Init() and HAL tick start, before SpiLinkHw_init(). */
void J1850_Port_init(void);

#ifdef __cplusplus
}
#endif
#endif
