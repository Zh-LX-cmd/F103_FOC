#ifndef FOC_H
#define FOC_H


void PWM_Init(void);
void Set_PWM_Duty(float d_u, float d_v, float d_w);
void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);



#endif 
