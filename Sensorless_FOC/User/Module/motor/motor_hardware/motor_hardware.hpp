#ifndef MOTOR_HARDWARE_HPP
#define MOTOR_HARDWARE_HPP
void Speed_Init(void);
void PWM_Init(void);
void Current_Sample_Init(void);
void adc_offset_calibration(float *adc_offset_u,float *adc_offset_v);
void Set_PWM_Duty(float d_u, float d_v, float d_w);
float Get_Zero_Angle(const volatile float *encoder_angle);
#endif