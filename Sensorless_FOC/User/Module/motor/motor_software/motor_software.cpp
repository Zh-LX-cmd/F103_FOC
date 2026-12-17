/**
 * @file motor_software.cpp
 * @brief 此文件夹专门放置电机软件层 只负责收集底层数据并计算电机所需
 * @version 1.0
 */


#include "motor_software.hpp"
#include "motor_software.h"
#include "cascade_pid_config.hpp"
#include "motor_hardware.hpp"
#include "arm_math.h"
#include "user_math.h"
#include "foc.hpp"
#include "config.h"
#include "filter.h"
#include "../../dwt/dwt_timer.hpp"

#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
static constexpr uint32_t vf_voltage_handoff_ms = 10U;
static constexpr uint32_t vf_voltage_handoff_steps = (motor_control_freq * vf_voltage_handoff_ms + 999U) / 1000U;
#endif

/**
 * @brief 获取底盘控制类的唯一实例
 * @return 底盘控制类指针
 * @note 单例在cpp里写会在此处创建，如果写在类里会在第一调用的地方出现，如果第一次调用时在中断或者回调里会出现问题，导致程序卡死
 */
Motor_c* Motor_c::GetInstance()     //单例模式，返回类的唯一实例
{
    static Motor_c instance;
    return &instance;
}
/* 函数定义    ---------------------------------------------------------------------------------------------------------*/
/***********************************************************************************************************************
 * @brief 底盘类构造函数
 *
 * @note 无
 **********************************************************************************************************************/
Motor_c::Motor_c()
{

}

/***********************************************************************************************************************
* @brief 底盘类析构函数
*
* @note 写着玩的
**********************************************************************************************************************/

Motor_c::~Motor_c()
{

}


void Motor_c::Motor_Init()
{
    if (IsReady()) return;
    foc_ = Foc_c::GetInstance();
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS || SMO_DEBUG_ENABLE
    foc_->Smo_Var_Init();
#endif
    controller_.context.type = control_type_null;
    controller_.context.position = deg2rad(motor_default_position_deg);
    controller_.context.speed = motor_default_speed_rpm;
    controller_.context.max_speed = motor_max_speed_rpm;
    controller_.context.max_torque_norm = motor_max_torque_norm;
    mt6701_ = MT6701_c::GetInstance();
    angle_initialized_ = false;
    encoder_angle_last_ = 0.0f;
    rotor_speed = 0.0f;
    encoder_speed = 0.0f;
    speed_filter = {0.0f, 0.0f, speed_filter.alpha, false};
    id_filter = {0.0f, 0.0f, id_filter.alpha, false};
    iq_filter = {0.0f, 0.0f, iq_filter.alpha, false};
    // 保留原增益初值；积分限值单位跟随对应 PID 输出，calc 中还受本次输出上限约束。
    Set_Motor_PID(
        {1.5f, 0.0f, 20.0f, 0},
        {0.0008f, 0.00004f, 0.0f, 0.6},
        {1.2f, 0.01f, 0.0f, 0.5},
        {1.2f, 0.01f, 0.0f, 0.5});
    controller_.cascade_pid.pid_position.init(Cascade_PID_Config::position);
    controller_.cascade_pid.pid_speed.init(Cascade_PID_Config::speed);
    controller_.cascade_pid.pid_torque_d.init(Cascade_PID_Config::torque_d);
    controller_.cascade_pid.pid_torque_q.init(Cascade_PID_Config::torque_q);
    Speed_Init(); // 先启动 TIM3，编码器初始化等待和零点校准期间才有新帧
    encoder_init_ok_ = mt6701_->MT6701_Init();
    if (!encoder_init_ok_) return;
    Current_Sample_Init();
    PWM_Init(); // 零占空比启动 TIM1，触发同步注入采样。
    adc_offset_ready_ = Wait_Adc_Offset_Complete();
    if (!adc_offset_ready_) return; // 超时不对齐、不进入运行态，保持零输出。
    foc_->sensorless_control_state = sensorless_control_state_d; // 进入 d 轴对齐和零点校准阶段
    Calibrate_Zero_Angle();
    foc_->sensorless_control_state = sensorless_control_state_openloop; // 校准完成，准备开环拖动
    Update_Rotor_Data();
    initialized_ = true;
}


void Motor_c::Set_Motor_PID(
        const PID_c::Config &position_config,
        const PID_c::Config &speed_config,
        const PID_c::Config &torque_d_config,
        const PID_c::Config &torque_q_config)
{
    controller_.pid_position.init(position_config);
    controller_.pid_speed.init(speed_config);
    controller_.pid_torque_d.init(torque_d_config);
    controller_.pid_torque_q.init(torque_q_config);
}


void Motor_c::Calibrate_Zero_Angle()
{
    rotor_angle_mech_zero = Get_Zero_Angle(&mt6701_->encoder_angle);
}

void Motor_c::Update_Rotor_Data()
{
    rotor_angle_mech = loop_fp32_constrain(mt6701_->encoder_angle - rotor_angle_mech_zero, -PI, PI); // 校准位置为 0，机械角范围 [-π, π]
    rotor_angle_elec = loop_fp32_constrain(rotor_angle_mech * POLE_PAIRS, 0.0f, 2.0f * PI);
    // 本周期 PLL 更新前计算最短电角度差，正值表示 PLL 角度超前编码器。
    sensorless_theta_error = loop_fp32_constrain(foc_->pll_hat_theta_e - rotor_angle_elec, -PI, PI);
}

 
void Motor_c::Update_Debug_Angles()
{
    if (!IsReady()) return;
    // 仅供观察，主循环每 1 ms 调用；控制用 rad 电角度仍按 ADC 周期更新。
    ang_mech_zero_deg = rad2deg(rotor_angle_mech_zero);
    ang_mech_deg = rad2deg(rotor_angle_mech);
    ang_elec_deg = rad2deg(rotor_angle_elec);
}

void Motor_c::Calc_Speed()
{
    const float encoder_angle_now = mt6701_->encoder_angle;

    // 首次仅保存角度，等待下一次采样形成有效角度差。
    if (!angle_initialized_)
    {
        encoder_angle_last_ = encoder_angle_now;
        angle_initialized_ = true;
    }
    else
    {
        float diff_angle = loop_fp32_constrain(encoder_angle_now - encoder_angle_last_, -PI, PI);
        encoder_angle_last_ = encoder_angle_now;
        float _motor_speed = diff_angle * motor_speed_calc_freq * rad2rpm; // 机械转速，单位 RPM
        encoder_speed = low_pass_filter(_motor_speed, &speed_filter);
    }

#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    // 保留 PLL 估计转速，供无感控制和编码器转速对照。
    rotor_speed = sensorless_restart_pending_ ? 0.0f : foc_->pll_hat_speed_e * (rad2rpm / POLE_PAIRS);
#else
    rotor_speed = encoder_speed;
#endif
}

void Motor_c::Calc_Current(float motor_i_u , float motor_i_v)
{
    // 模式切换时只重算电流，不重复执行 SMO/PLL。
    Calc_Current_Clarke(motor_i_u, motor_i_v);
    Calc_Current_Park();
}

void Motor_c::Calc_Current_Clarke(float motor_i_u, float motor_i_v)
{
    motor_i_uvw.u = motor_i_u;
    motor_i_uvw.v = motor_i_v;
    motor_i_uvw.w = -(motor_i_u + motor_i_v);


    // Clarke 变换（电流单位：A，假设 i_u + i_v + i_w = 0）：
    // i_alpha = i_u
    // i_beta  = (i_u + 2 * i_v) / sqrt(3)
    arm_clarke_f32(motor_i_uvw.u, motor_i_uvw.v, &motor_i_ab.alpha, &motor_i_ab.beta);
}

void Motor_c::Calc_Current_Park()
{
    DwtTimerScope timer(current_calc_timing);
    Update_Control_Angle();
    float _motor_i_d;
    float _motor_i_q;
    arm_park_f32(motor_i_ab.alpha, motor_i_ab.beta, &_motor_i_d, &_motor_i_q, park_sin_, park_cos_);

    motor_i_dq.d = low_pass_filter(_motor_i_d, &id_filter);
    motor_i_dq.q = low_pass_filter(_motor_i_q, &iq_filter);
}

void Motor_c::Calc_UV_Alpha_Beta()
{
    // 合并星点电位扣除和 Clarke，输入仍为上一周期实际下发的三相占空比。
    motor_u_ab.alpha = (2.0f * motor_duty.u - motor_duty.v - motor_duty.w) * (U_BUS / 3.0f);
    motor_u_ab.beta = (motor_duty.v - motor_duty.w) * (U_BUS * INV_SQRT3);
}

void Motor_c::Update_Sensorless_Observer()
{
    if (!IsReady() || controller_.context.type == control_type_null) return;
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    if (sensorless_restart_pending_) return;
    if (foc_->sensorless_control_state != sensorless_control_state_openloop
        && foc_->sensorless_control_state != sensorless_control_state_closeloop) return;
#endif
    // 新电流对应此前输出的电压；此时尚未计算本周期的新占空比。
    Calc_UV_Alpha_Beta();
    {
        DwtTimerScope timer(smo_timing);
        foc_->Smo(motor_i_ab, motor_u_ab);
    }
    {
        DwtTimerScope timer(pll_timing);
        foc_->PLL(); // Park 尚未更新，PLL 按自己的当前估计角度独立查表
    }
}


/**
 * @brief 按控制方式选择电角度，更新查表索引与 Park/逆 Park 共用的正余弦。
 * @note 无感 null、d 状态使用固定电角度 0；此时 dq 相对于固定对齐轴。
 *       只更新计算角度，不改变运行状态或 PWM，不阻止电流计算。
 */
void Motor_c::Update_Control_Angle()
{
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    float angle = 0.0f;
    switch (foc_->sensorless_control_state)
    {
    case sensorless_control_state_openloop:
        angle = openloop_theta_e;
        break;
    case sensorless_control_state_closeloop:
#if SENSORLESS_ENCODER_ANGLE_TEST
        angle = (controller_.context.type == control_type_speed_torque) ? rotor_angle_elec : foc_->pll_hat_theta_e;
#else
        angle = foc_->pll_hat_theta_e;
#endif
        break;
    case sensorless_control_state_null:
    case sensorless_control_state_d:
    default:
        angle = 0.0f; // 未运行时仍计算固定坐标系下的 dq 电流
        break;
    }
#else
    float angle = rotor_angle_elec; // 编码器已完成减零点、乘极对数，单位 rad
    if (controller_.context.type == control_type_openloop_vf
             || controller_.context.type == control_type_openloop_If)
    {
        angle = openloop_theta_e; // 显式 VF/IF 测试模式同样使用开环角度
    }
#endif
    // 编码器、开环与 PLL 角度均已在各自更新处回绕，无需再次处理。
    control_angle_index = rad_to_index(angle);
    park_sin_ = sin_table(control_angle_index);
    park_cos_ = cos_table(control_angle_index);
    park_sincos_valid_ = true;
}


void Motor_c::Select_Ctrl_Type()
{
    DwtTimerScope timer(control_step_timing);
    if (!IsReady()) return;
    Handle_Control_Mode_Change();
    switch (controller_.context.type)
    {
    case control_type_openloop_vf:
        Openloop_VF_Control();
        break;
    case control_type_openloop_If:
        Openloop_IF_Control();
        break;
    case control_type_position:
        controller_.context.position = deg2rad(ang_mech_target_deg);
        Position_Control(controller_.context.position);
        break;
    case control_type_speed:
        Speed_Control(controller_.context.speed);
        break;
    case control_type_torque:
        controller_.context.torque_norm_d = motor_i_dq_target.d * (1.0f / MAX_CURRENT);
        controller_.context.torque_norm_q = motor_i_dq_target.q * (1.0f / MAX_CURRENT);
        Torque_Control(controller_.context.torque_norm_d, controller_.context.torque_norm_q);
        break;
    case control_type_speed_torque:
        Speed_Torque_Control(controller_.context.speed, controller_.context.max_torque_norm);
        break;
    case control_type_position_speed_torque:
        controller_.context.position = deg2rad(ang_mech_target_deg);
        Position_Speed_Torque_Control(controller_.context.position, controller_.context.max_speed, controller_.context.max_torque_norm);
        break;
    case control_type_null:
    default:
        Motor_Disable();
        break;
    }
}





void Motor_c::Foc_Step(float d, float q)
{
if (!IsReady())
{
    return;
}
stop_state_reset_ = false; // 已恢复控制输出，下次停机需要重新清理状态。
{
    DwtTimerScope timer(svpwm_calc_timing);
    // SPWM/SVPWM 均复用本次 Park 的查表结果，保证 dq 坐标系一致。
    foc_->PWM_Calc_SinCos(park_sin_, park_cos_, d, q, &motor_duty.u, &motor_duty.v, &motor_duty.w);
}
    Set_PWM_Duty(motor_duty.u, motor_duty.v, motor_duty.w);
}

    float Motor_c::Position_Loop(float rad, float output_limit)
{
    float diff = loop_fp32_constrain(rad - rotor_angle_mech, -PI, PI );
    return controller_.pid_position.calc(diff, output_limit);
}

float Motor_c::Speed_Loop(float speed_rpm, float output_limit)
{
    return Speed_Loop(speed_rpm, output_limit, controller_.pid_speed);
}

float Motor_c::Speed_Loop(float speed_rpm, float output_limit, PID_c &pid)
{
    // 速度环按 1 kHz 更新，其余 ADC 周期保持输出；PID 参数不变。
    const bool update_speed = speed_loop_divider_ == 0U;
    if (++speed_loop_divider_ >= motor_control_freq / motor_speed_calc_freq)
        speed_loop_divider_ = 0U;
    if (!update_speed)
        return user_val_limit(pid.output, -output_limit, output_limit);
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    if (controller_.context.type == control_type_speed_torque
        && foc_->sensorless_control_state == sensorless_control_state_closeloop)
    {
        const float speed_step = SENSORLESS_SPEED_RAMP_RPM_S / motor_speed_calc_freq;
        speed_ramp_rpm = user_ramp(speed_ramp_rpm, speed_rpm, speed_step);
        speed_rpm = speed_ramp_rpm;
    }
#endif
    float feedback_speed = rotor_speed;
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS && SENSORLESS_ENCODER_SPEED_TEST
    if (controller_.context.type == control_type_speed_torque
        && foc_->sensorless_control_state == sensorless_control_state_closeloop)
    {
        feedback_speed = encoder_speed;
    }
#endif
    return pid.calc(speed_rpm - feedback_speed, output_limit);
}
float Motor_c::Torque_D_Loop(float d)
{
    float diff = d - motor_i_dq.d * (1.0f / MAX_CURRENT);
    return controller_.pid_torque_d.calc(diff, motor_max_torque_norm); // d 轴调制指令
}

float Motor_c::Torque_Q_Loop(float q)
{
    float diff = q - motor_i_dq.q * (1.0f / MAX_CURRENT);
    return controller_.pid_torque_q.calc(diff, motor_max_torque_norm); // q 轴调制指令
}

void Motor_c::Position_Control(float rad)
{
    float d = 0;
    float q = Position_Loop(rad, motor_max_torque_norm); // 直接位置环输出为 q 轴调制指令
    Foc_Step(d, q);
}

void Motor_c::Speed_Control(float speed)
{
    Foc_Step(0.0f, Speed_Loop(speed, motor_max_torque_norm));
}
void Motor_c::Torque_Control(float torque_norm_d, float torque_norm_q)
{
    float d = Torque_D_Loop(torque_norm_d);
    float q = Torque_Q_Loop(torque_norm_q);
    Foc_Step(d, q);
}

void Motor_c::Speed_Torque_Control(float speed_rpm, float max_torque_norm)
{
    max_torque_norm = user_val_limit(max_torque_norm, 0.0f, 1.0f);
    const float torque_norm = Speed_Loop(speed_rpm, max_torque_norm);
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    if (vf_voltage_handoff_steps_left_ != 0U)
    {
        Apply_VF_Voltage_Handoff(torque_norm);
        return;
    }
#endif
    Torque_Control(0.0f, torque_norm);
}

#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
static float Preload_Current_PI(PID_c &pid, float voltage)
{
    // P、D 已用本拍的电流误差更新，积分补足剩余的调制量。
    const float integral_limit = user_val_limit(pid.config.integral_limit, 0.0f, motor_max_torque_norm);
    pid.integral = user_val_limit(voltage - pid.p_term - pid.d_term, -integral_limit, integral_limit);
    pid.output = user_val_limit(pid.p_term + pid.integral + pid.d_term, -motor_max_torque_norm, motor_max_torque_norm);
    return pid.output;
}

void Motor_c::Apply_VF_Voltage_Handoff(float torque_norm)
{
    float d = Torque_D_Loop(0.0f);
    float q = Torque_Q_Loop(torque_norm);
    if (vf_voltage_handoff_steps_left_ == vf_voltage_handoff_steps)
    {
        // 用闭环首拍的 Park 角度将最后一拍 VF 的 αβ 电压换算成 dq。
        DqAxis last_voltage;
        arm_park_f32(foc_->alpha, foc_->beta, &last_voltage.d, &last_voltage.q, park_sin_, park_cos_);
        d = Preload_Current_PI(controller_.pid_torque_d, last_voltage.d);
        q = Preload_Current_PI(controller_.pid_torque_q, last_voltage.q);
        vf_voltage_offset_ = {last_voltage.d - d, last_voltage.q - q};
    }

    // 逐步撤掉积分限幅留下的电压差，电流环持续更新。
    const float weight = vf_voltage_handoff_steps_left_ * (1.0f / vf_voltage_handoff_steps);
    --vf_voltage_handoff_steps_left_;
    d = user_val_limit(d + weight * vf_voltage_offset_.d, -motor_max_torque_norm, motor_max_torque_norm);
    q = user_val_limit(q + weight * vf_voltage_offset_.q, -motor_max_torque_norm, motor_max_torque_norm);
    Foc_Step(d, q);
}
#endif

// 复用双环结构，三环继续使用独立 PID 参数和积分状态。
void Motor_c::Speed_Torque_Control(float speed_rpm, float max_torque_norm, Cascade_PID_t &pid)
{
    max_torque_norm = user_val_limit(max_torque_norm, 0.0f, 1.0f);
    const float torque_norm = Speed_Loop(speed_rpm, max_torque_norm, pid.pid_speed);
    const float d = pid.pid_torque_d.calc(-motor_i_dq.d * (1.0f / MAX_CURRENT), motor_max_torque_norm);
    const float q = pid.pid_torque_q.calc(torque_norm - motor_i_dq.q * (1.0f / MAX_CURRENT), motor_max_torque_norm);
    Foc_Step(d, q);
}

void Motor_c::Position_Speed_Torque_Control(float position, float max_speed, float max_torque_norm)
{
    const float speed_limit = max_speed > 0.0f ? max_speed : 0.0f;
    Cascade_PID_t &pid = controller_.cascade_pid;
    const float position_error = loop_fp32_constrain(position - rotor_angle_mech, -PI, PI);
    const float speed_rpm = pid.pid_position.calc(position_error, speed_limit);
    Speed_Torque_Control(speed_rpm, max_torque_norm, pid);
}

void Motor_c::Openloop_VF_Control()
{
    // 按方向爬升电角速度，不使用编码器角度或 PID 计算输出。
    openloop_speed_e += openloop_dir * OPENLOOP_ACC_E * MOTOR_ADC_DT;
    openloop_speed_e = user_val_limit(openloop_speed_e, -OPENLOOP_MAX_SPEED_E, OPENLOOP_MAX_SPEED_E);

    const float K = openloop_dir * OPENLOOP_VF_K;

    openloop_vf_output = (K + PSI_F * openloop_speed_e) * (SQRT3 / U_BUS); // u_q=K+\omega\psi_f
    openloop_vf_output = user_val_limit(openloop_vf_output,- motor_max_torque_norm, motor_max_torque_norm); // 限幅在 0～1
    Foc_Step(0.0f, openloop_vf_output);
    // 本周期输出后再积分，下一周期 Park 与 PWM 共同使用新角度。
    openloop_theta_e = loop_fp32_constrain(openloop_theta_e + openloop_speed_e * MOTOR_ADC_DT, 0.0f, 2 * PI);
}


void Motor_c::Openloop_IF_Control()
{
    // 电流目标单位为 A；反馈与电压输出使用本周期同一开环角度。
    openloop_iq_ref += openloop_dir * OPENLOOP_IF_ACC * MOTOR_ADC_DT;


    openloop_iq_ref = user_val_limit(openloop_iq_ref, -OPENLOOP_IF_IQ_MAX, OPENLOOP_IF_IQ_MAX); // 当前 ±0.5 A

    // d/q 为归一化电压，不是电流。
    float d = Torque_D_Loop(0.0f);
    float q = Torque_Q_Loop(openloop_iq_ref * (1.0f / MAX_CURRENT));
    Foc_Step(d, q);

    // 更新下一周期的开环速度和角度，避免与本次 Park 使用的角度错开。
    openloop_speed_e += openloop_dir * OPENLOOP_ACC_E * MOTOR_ADC_DT;
    openloop_speed_e = user_val_limit(openloop_speed_e, -OPENLOOP_MAX_SPEED_E, OPENLOOP_MAX_SPEED_E);
    openloop_theta_e = loop_fp32_constrain(openloop_theta_e + openloop_speed_e * MOTOR_ADC_DT, 0.0f, 2 * PI);
}

void Motor_c::Motor_Disable()
{
    // 保持停机，直到外部明确设置运行模式。
    controller_.context.type = control_type_null;
    Set_PWM_Duty(0.0f, 0.0f, 0.0f);
    if (stop_state_reset_) return; // 停机保持期间不再重复清理 PID 和开环变量。

    smo_ready_started_ = false;
    park_sincos_valid_ = false;
    smo_check_started_ = false;
    motor_duty = {0.0f, 0.0f, 0.0f};
    openloop_speed_e = 0.0f;
    openloop_theta_e = 0.0f;
    openloop_vf_output = 0.0f;
    openloop_iq_ref = 0.0f;
    speed_ramp_rpm = 0.0f;
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    vf_voltage_handoff_steps_left_ = 0U;
    foc_->sensorless_control_state = sensorless_control_state_openloop;
    sensorless_restart_pending_ = true; // 下次明确启动时一次性复位观测器，避免停机每周期计算 expf
    rotor_speed = 0.0f;
#endif
    // 清空位置式 PID 的积分、历史误差和输出，保留各自 config。
    controller_.pid_position.init();
    controller_.pid_speed.init();
    controller_.pid_torque_d.init();
    controller_.pid_torque_q.init();
    controller_.cascade_pid.pid_position.init();
    controller_.cascade_pid.pid_speed.init();
    controller_.cascade_pid.pid_torque_d.init();
    controller_.cascade_pid.pid_torque_q.init();
    stop_state_reset_ = true;
}

void Motor_c::Handle_Control_Mode_Change()
{
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    if (sensorless_restart_pending_
        && (controller_.context.type == control_type_openloop_vf
            || controller_.context.type == control_type_openloop_If))    //手动重启恢复无感时的观测器
    {
        foc_->Smo_Var_Init();
        foc_->sensorless_control_state = sensorless_control_state_openloop;
        sensorless_restart_pending_ = false;
        id_filter = {0.0f, 0.0f, id_filter.alpha, false};
        iq_filter = {0.0f, 0.0f, iq_filter.alpha, false};
        Calc_Current(motor_i_uvw.u, motor_i_uvw.v);
    }
    else if (sensorless_restart_pending_)
    {
        controller_.context.type = control_type_null; // 停机后须明确选择 VF/IF 重新启动
    }
    // 无感非运行状态统一转为停机模式，由控制入口执行失能。
    if (foc_->sensorless_control_state != sensorless_control_state_openloop
        && foc_->sensorless_control_state != sensorless_control_state_closeloop)
    {
        controller_.context.type = control_type_null;
    }
#endif
    const Motor_Control_Type type = controller_.context.type;
    if (type != last_control_type_)
    {
        smo_ready_started_ = false; // 模式变化后重新累计交接就绪时间
        speed_loop_divider_ = 0U; // 切换模式后首个周期立即更新速度环
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
        const bool vf_handoff = last_control_type_ == control_type_openloop_vf
                             && type == control_type_speed_torque
                             && foc_->sensorless_control_state == sensorless_control_state_closeloop;
        vf_voltage_handoff_steps_left_ = vf_handoff ? vf_voltage_handoff_steps : 0U;
        if (type == control_type_speed_torque)
        {
            // VF/IF 交接从开环指令速度起步，其余模式切入从当前反馈速度起步。
            speed_ramp_rpm = (last_control_type_ == control_type_openloop_vf || last_control_type_ == control_type_openloop_If)
                ? openloop_speed_e * (rad2rpm / POLE_PAIRS) : rotor_speed;
        }
#endif
        if (type == control_type_openloop_If || last_control_type_ == control_type_openloop_If)   //清零电流的PID积分，IF模式和其他控制模式的累计应该不公用
        {
            controller_.pid_torque_d.init();
            controller_.pid_torque_q.init();
            if (type == control_type_openloop_If)          //进入 IF，从零爬升
            {
                openloop_speed_e = 0.0f;
                openloop_theta_e = 0.0f;
                openloop_iq_ref = 0.0f;
            }
            // dq 坐标系切换时丢弃旧滤波状态，并用本次相电流重新计算反馈。
            id_filter = {0.0f, 0.0f, id_filter.alpha, false};
            iq_filter = {0.0f, 0.0f, iq_filter.alpha, false};
            Calc_Current(motor_i_uvw.u, motor_i_uvw.v);
        }
        last_control_type_ = type;
    }
}


/*************************************************************************写在主循环的函数*****************************************************************************************/

/**
 * @brief 开环达到配置的RPM门槛且观测器条件持续满足后，交接到无感闭环。
 */
void Motor_c::Switch_To_Sensorless_ClosedLoop()
{
    // 初始化完成后才允许访问观测器并执行交接。
    if (!IsReady()) return;

    // 仅在启动复位完成、VF/IF开环正在运行时累计就绪时间。
    if (sensorless_restart_pending_
        || (controller_.context.type != control_type_openloop_vf
            && controller_.context.type != control_type_openloop_If)
        || foc_->sensorless_control_state != sensorless_control_state_openloop)
    {
        smo_ready_started_ = false;
        return;
    }

    // 主循环按1ms采样判断，避免调用速度改变滤波系数的实际作用。
    const uint32_t now = HAL_GetTick();
    if (now - smo_ready_check_tick_ < 1U) return;
    smo_ready_check_tick_ = now;
    if (!foc_->SMO_Is_Ready(openloop_speed_e))
    {
        smo_ready_started_ = false; // 任一条件不满足，重新累计
        return;
    }
    if (!smo_ready_started_)
    {
        smo_ready_start_tick_ = now;
        smo_ready_started_ = true;
    }
    if (now - smo_ready_start_tick_ < SMO_READY_HOLD_MS) return;

    // 连续满足就绪条件后才屏蔽中断执行现有交接赋值。
    {
        const uint32_t irq_mask = __get_PRIMASK();
        __disable_irq(); // 仅满足交接条件时进入临界区，不在开环爬升期间反复屏蔽。
        // 延续已通过就绪检查的估计状态，给首拍速度环提供 PLL 速度反馈。
        rotor_speed = foc_->pll_hat_speed_e * (rad2rpm / POLE_PAIRS);
        controller_.context.speed = openloop_dir * SENSORLESS_TARGET_SPEED_RPM; // 带方向的闭环目标，机械RPM
        sensorless_closedloop_tick_ = HAL_GetTick();
        smo_check_tick_ = sensorless_closedloop_tick_;
        smo_check_started_ = true;
        foc_->sensorless_control_state = sensorless_control_state_closeloop;

        controller_.context.type = control_type_speed_torque; // 切换到闭环后，默认使用速度-力矩模式
        __set_PRIMASK(irq_mask);
    }
}

 
/**
 * @brief 无感闭环每 1 ms 更新失锁滤波，前 500 ms 只滤波，之后异常时撤掉 PWM 输出。
 * @note 使用 HAL 毫秒时基；退出闭环或停机时复位计时。
 *       主循环调用，内部按 HAL 时基限为每 1 ms 更新一次；主循环阻塞会延迟检测。
 */
void Motor_c::Check_Smo_Lose()
{
    if (!IsReady()) return;
    if (foc_->sensorless_control_state != sensorless_control_state_closeloop
        || controller_.context.type == control_type_null)
    {
        smo_check_started_ = false;
        return;
    }

    const uint32_t now = HAL_GetTick();
    if (!smo_check_started_)
    {
        sensorless_closedloop_tick_ = now;
        smo_check_tick_ = now;
        smo_check_started_ = true;
    }
    if (now - smo_check_tick_ < 1U) return;
    smo_check_tick_ = now;

    // 等待期也持续建立滤波状态，但只有保护启用后才记录故障并停机。
    const bool protection_enabled = now - sensorless_closedloop_tick_ > 500U;
    const bool lost = foc_->SMO_Check_Lose(protection_enabled);
    if (protection_enabled && lost)
    {
        // 避免控制中断在切换模式与清理状态之间再次写入运行占空比。
        const uint32_t irq_mask = __get_PRIMASK();
        __disable_irq();
        controller_.context.type = control_type_null;
        Motor_Disable();
        __set_PRIMASK(irq_mask);
    }
}




extern "C" void Motor_Init(void)
{
    Motor_c::GetInstance()->Motor_Init();
}

extern "C" bool Motor_IsReady(void)
{
    return Motor_c::GetInstance()->IsReady();
}


extern "C" void Sensorless_Control_Update()
{
    const uint32_t now = HAL_GetTick();
    Update_Dwt_Timing_Us(now);
    static uint32_t debug_angle_tick = 0;
    if (now - debug_angle_tick >= 1U)
    {
        debug_angle_tick = now;
        Motor_c::GetInstance()->Update_Debug_Angles();
    }
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    Motor_c::GetInstance()->Switch_To_Sensorless_ClosedLoop();
    Motor_c::GetInstance()->Check_Smo_Lose();
#endif
}

