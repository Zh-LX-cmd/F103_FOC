#ifndef MOTOR_CONF_H
#define MOTOR_CONF_H

typedef struct 
{
    float Kp;
    float Ki;
    float Kd;
}PID_Config_t;


// 电机物理参数：
#define POLE_PAIRS 7 // 极对数

// 电路参数：
#define R_SHUNT 0.02f          // 电流采样电阻，欧姆
#define OP_GAIN 50             // 运放放大倍数
#define MAX_CURRENT 2.0f       // 电流环归一化参考，A；不是独立过流保护
#define ADC_REFERENCE_VOLT 3.3f // 电流采样adc参考电压，伏
#define ADC_BITS 12            // ADC精度，bit


// 单片机配置参数：
#define motor_timer_clock_hz 72000000U // 当前时钟树下 TIM1/TIM3 输入时钟，Hz
#define motor_pwm_freq 20000U         // 中心对齐 PWM 的实际频率，Hz
#define motor_control_freq 4000U      // TIM1 更新事件 / ADC 控制回调频率，Hz
#define motor_speed_calc_freq 1000U   // TIM3 测速频率，Hz
#define motor_tim1_arr (motor_timer_clock_hz / (2U * motor_pwm_freq))
#define motor_tim1_repetition (2U * motor_pwm_freq / motor_control_freq - 1U)
#define motor_tim3_prescaler (motor_timer_clock_hz / 1000000U - 1U)
#define motor_tim3_arr (1000000U / motor_speed_calc_freq - 1U)
#define encoder_init_timeout_ms 100U  // 初始化等待有效帧的最长时间，ms

#if motor_pwm_freq == 0U || motor_control_freq == 0U || motor_speed_calc_freq == 0U
#error "Motor frequencies must be positive"
#else
#if motor_timer_clock_hz % (2U * motor_pwm_freq) != 0U
#error "PWM frequency must divide half the timer clock"
#endif
#if (2U * motor_pwm_freq) % motor_control_freq != 0U || motor_tim1_repetition > 255U
#error "ADC control frequency cannot be represented by TIM1 RCR"
#endif
#if motor_timer_clock_hz % 1000000U != 0U || 1000000U % motor_speed_calc_freq != 0U
#error "Speed frequency must exactly divide the 1 MHz counter clock"
#endif
#if motor_tim1_arr == 0U || motor_tim1_arr > 65535U || motor_tim3_arr > 65535U
#error "Motor timer ARR exceeds the 16-bit timer range"
#endif
#endif

// 软件参数：
#define motor_default_position_deg 90.0f   // 目标机械角度，单位 °；不是校准零偏，按当前零点坐标系解释
#define motor_default_speed_rpm 286.4789f  // 原版速度示例 30 rad/s 换算为 RPM
#define motor_default_torque_d 0.0f
#define motor_default_torque_q 0.4f        // 原版归一化力矩目标
#define position_cycle (6.0f * 3.14159265358979323846f) // 预留多圈周期，rad；当前单圈位置环未使用


#ifdef __cplusplus
extern "C" {
#endif

extern PID_Config_t position_config;
extern PID_Config_t speed_config;
extern PID_Config_t torque_d_config;
extern PID_Config_t torque_q_config;

#ifdef __cplusplus
}
#endif


#endif
