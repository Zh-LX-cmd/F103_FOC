#ifndef MOTOR_CONF_H
#define MOTOR_CONF_H

#define MOTOR_FEEDBACK_ENCODER 0
#define MOTOR_FEEDBACK_SENSORLESS 1
#define SMO_DEBUG_ENABLE 1 // 有感时也运行 SMO＋PLL 供观察，不接管控制或执行失锁停机
#define SENSORLESS_ENCODER_SPEED_TEST 0 // 无感双环对照：1 用编码器转速，0 用 PLL 转速
#define SENSORLESS_ENCODER_ANGLE_TEST 0 // 无感双环对照：1 用编码器电角度，0 用 PLL 电角度
// 修改此宏后重新编译；当前使用无感反馈。
#ifndef MOTOR_FEEDBACK_MODE
#define MOTOR_FEEDBACK_MODE MOTOR_FEEDBACK_SENSORLESS
#endif
#if MOTOR_FEEDBACK_MODE != MOTOR_FEEDBACK_ENCODER && MOTOR_FEEDBACK_MODE != MOTOR_FEEDBACK_SENSORLESS
#error "Invalid MOTOR_FEEDBACK_MODE"
#endif

// 电机物理参数：
#define POLE_PAIRS 7 // 极对数
#define PSI_F 0.00257f // 永磁磁链，单位 Wb
#define MOTOR_RS 5.5f // 相电阻，Ω
#define MOTOR_LS 0.00085f // 相电感，H


// 电机控制参数
#define MOTOR_MAX_CURRENT 1.0f //软件限制的电机最大电流，安培A
#define MOTOR_MAX_SPEED_RAD 150.0f // 软件限制的电机最大转速，弧度每秒
#define SENSORLESS_TARGET_SPEED_RPM OPENLOOP_MAX_SPEED_RPM // 闭环目标与开环最高速度一致，机械RPM
#define SENSORLESS_SPEED_RAMP_RPM_S 2000.0f // 无感闭环目标速度加减速斜率，机械 RPM/s

#define motor_default_position_deg 00.0f   // 目标机械角度，单位 °；不是校准零偏，按当前零点坐标系解释
#define motor_default_speed_rpm 0.0f      //  默认机械速度
#define motor_max_speed_rpm 1000.0f        // 串级控制最大机械速度幅值，RPM
#define motor_max_torque_norm 0.7f        // 串级控制最大归一化 q 轴电流幅值，0～1


// 电路参数：
#define U_BUS 12.0f    // 母线电压，单位 V
#define R_SHUNT 0.02f          // 电流采样电阻，欧姆
#define OP_GAIN 50             // 运放放大倍数
#define ADC_REFERENCE_VOLT 3.3f // 电流采样adc参考电压，伏
#define MAX_CURRENT 2.0f       // 电流环归一化参考，A；不是独立过流保护
#define ADC_BITS 12            // ADC精度，bit

//开环参数
#define OPENLOOP_ACC_E (POLE_PAIRS * 100.0f)         // VF/IF 电角加速度，rad/s²
#define MOTOR_ADC_DT (1.0f / motor_control_freq)     // ADC 控制周期，s
#define OPENLOOP_MAX_SPEED_RPM 950.0f // VF/IF最大开环机械速度幅值，RPM
#define OPENLOOP_MAX_SPEED_E (OPENLOOP_MAX_SPEED_RPM * (2.0f * PI / 60.0f) * POLE_PAIRS) // 内部电角速度，rad/s
#define OPENLOOP_VF_K 2.0f                           // VF控制的K常数
#define OPENLOOP_IF_ACC 5.0f                         // IF电流爬升速率，A/s
#define OPENLOOP_IF_IQ_MAX 0.5f                      // IF最大电流，A
// 无感就绪 开环切闭环 判断参数：
#define SMO_CHECK_READY_SPEED_RPM OPENLOOP_MAX_SPEED_RPM // 交接门槛与开环最高速度一致，机械RPM
#define SMO_CHECK_READY_SPEED_E (SMO_CHECK_READY_SPEED_RPM * (2.0f * PI / 60.0f) * POLE_PAIRS) // 内部电角速度，rad/s
#define SMO_CHECK_LOSE_SPEED_RPM 650.0f // 闭环 q 轴反电动势失锁检测对应的机械转速，RPM
#define SMO_CHECK_LOSE_SPEED_E (SMO_CHECK_LOSE_SPEED_RPM * (2.0f * PI / 60.0f) * POLE_PAIRS)
#define SMO_READY_SPEED_ERROR_RPM 80.0f             // 估计速度与开环速度允许的绝对偏差，RPM
#define SMO_READY_PLL_ERROR 0.50f                   // 滤波后的鉴相误差绝对值上限，无量纲
#define SMO_READY_HOLD_MS 100U                      // 就绪条件连续满足时间，ms
#define SMO_READY_FILTER_ALPHA 0.05f                // 就绪判断专用低通系数，每1ms更新



#define SMO_K (MOTOR_MAX_SPEED_RAD * POLE_PAIRS * PSI_F) // 覆盖住最大的反电动势=最大转速*磁链常数
#define SMO_SAT_A (MOTOR_MAX_CURRENT / 10.0f)        // 用1/10的最大电流   sat的线性区通常很小，设置为10%的最大电流
#define SMO_PLL_KP 230.4f
#define SMO_PLL_KI 26550.0f // 连续积分增益，配置 PID 时乘 MOTOR_ADC_DT
#define SMO_PLL_OMEGA_MAX (MOTOR_MAX_SPEED_RAD * POLE_PAIRS) // 最大电角速度，rad/s




// 单片机配置参数：
#define motor_timer_clock_hz 72000000U // 当前时钟树下 TIM1/TIM3 输入时钟，Hz
#define motor_pwm_freq 20000U         // 中心对齐 PWM 的实际频率，Hz
#define motor_control_freq 4000U      // TIM1 更新事件 / ADC 控制回调频率，Hz
#define motor_speed_calc_freq 1000U   // 测速计算频率，Hz；TIM3 中断分频后执行
#define motor_tim1_arr (motor_timer_clock_hz / (2U * motor_pwm_freq))
#define motor_tim1_repetition (2U * motor_pwm_freq / motor_control_freq - 1U)
#define motor_tim3_prescaler (motor_timer_clock_hz / 1000000U - 1U)
#define motor_tim3_arr (1000000U / encoder_read_freq - 1U) // 4 kHz 中断，1 MHz 计数时 ARR=249
#define encoder_init_timeout_ms 100U  // 初始化等待有效帧的最长时间，ms
#define encoder_read_freq 4000U       // TIM3 中断/编码器读取频率，Hz

#if motor_speed_calc_freq > 0U
#if encoder_read_freq == 0U || encoder_read_freq % motor_speed_calc_freq != 0U
#error "Encoder read frequency must be a positive multiple of speed calculation frequency"
#endif
#endif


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





#endif
