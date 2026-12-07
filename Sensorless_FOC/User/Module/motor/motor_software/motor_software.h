#ifndef MOTOR_SOFTWARE_H
#define MOTOR_SOFTWARE_H

#include <stdbool.h>


#ifdef __cplusplus
extern "C" {
#endif

/* Call after GPIO, DMA, SPI1, TIM1 and TIM3 initialization. */
void Motor_Init(void);
bool Motor_IsReady(void);
void Sensorless_Control_Update();
#ifdef __cplusplus
}
#endif

#endif
