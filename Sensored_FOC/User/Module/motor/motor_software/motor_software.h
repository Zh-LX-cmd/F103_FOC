#ifndef MOTOR_SOFTWARE_H
#define MOTOR_SOFTWARE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Call after GPIO, DMA, SPI1, TIM1 and TIM3 initialization. */
void Motor_Init(void);

/* Open-loop electrical angle in degrees; increasing angle defines forward rotation. */
void Motor_Loop(float angle_deg);

#ifdef __cplusplus
}
#endif

#endif
