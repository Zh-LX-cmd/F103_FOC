#ifndef MOTOR_HARDWARE_HPP
#define MOTOR_HARDWARE_HPP


bool Speed_Init(void);
bool PWM_Init(void);
bool Current_Sample_Init(void);
void Motor_Init_Stop(void); // 初始化失败时关闭采样、测速和 PWM
void Set_PWM_Duty(float d_u, float d_v, float d_w);
float Get_Zero_Angle(const volatile float *encoder_angle);

#endif
