#ifndef MOTOR_SOFTWARE_H
#define MOTOR_SOFTWARE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Call after GPIO, DMA, SPI1, TIM1 and TIM3 initialization. */
void Motor_Init(void);

/* 初始化成功后为 true；具体失败阶段可在 Motor_c::init_error 中观察。 */
bool Motor_IsReady(void);

#ifdef __cplusplus
}
#endif

#endif
