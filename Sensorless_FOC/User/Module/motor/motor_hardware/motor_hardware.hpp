#ifndef MOTOR_HARDWARE_HPP
#define MOTOR_HARDWARE_HPP
void Speed_Init(void);
void PWM_Init(void);
void Current_Sample_Init(void);
void adc_offset_calibration(); // 每次注入完成调用一次，开机累计 512 次并计算零偏
bool Wait_Adc_Offset_Complete(); // 初始化阶段等待零偏采集完成，超时返回 false
void Set_PWM_Duty(float d_u, float d_v, float d_w);
float Get_Zero_Angle(const volatile float *encoder_angle);
#endif
