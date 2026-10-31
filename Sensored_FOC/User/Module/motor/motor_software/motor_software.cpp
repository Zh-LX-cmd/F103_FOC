/**
 * @file motor_software.cpp
 * @brief 此文件夹专门放置电机软件层 只负责收集底层数据并计算电机所需
 * @version 1.0
 */


#include "motor_software.hpp"
#include "motor_software.h"
#include "motor_hardware.hpp"
#include "arm_math.h"
#include "user_math.h"
#include "foc.hpp"
#include "config.h"
#include "filter.h"

// 每次从内存读取调试器可修改的增益；仅更新 A 系数，不清除 PID 历史状态。
static float Motor_PIDStep(arm_pid_instance_f32 *pid, float error)
{
    const volatile arm_pid_instance_f32 *live_pid = pid;
    const float kp = live_pid->Kp;
    const float ki = live_pid->Ki;
    const float kd = live_pid->Kd;
    const float a0 = kp + ki + kd;
    const float a1 = -kp - 2.0f * kd;
    const float a2 = kd;

    if (pid->A0 != a0 || pid->A1 != a1 || pid->A2 != a2)
    {
        pid->A0 = a0;
        pid->A1 = a1;
        pid->A2 = a2;
    }
    return arm_pid_f32(pid, error);
}







 /*--------------------------------------------------------------------------------------------------------- 回调函数*/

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
        if (IsReady())
        {
            return;
        }
        state = motor_state_initializing;
        init_error = motor_init_error_none;
        controller_.context.type = control_type_null;
        controller_.context.position = deg2rad(motor_default_position_deg);
        controller_.context.speed = motor_default_speed_rpm;
        controller_.context.torque_norm_d = motor_default_torque_d;
        controller_.context.torque_norm_q = motor_default_torque_q;
        mt6701_ = MT6701_c::GetInstance();
        angle_initialized_ = false;
        encoder_angle_last_ = 0.0f;
        rotor_speed = 0.0f;
        speed_filter = {0.0f, 0.0f, speed_filter.alpha, false};
        id_filter = {0.0f, 0.0f, id_filter.alpha, false};
        iq_filter = {0.0f, 0.0f, iq_filter.alpha, false};

        Set_Motor_PID(  position_config,
                        speed_config,
                        torque_d_config,
                        torque_q_config);
        // true：重新计算 A0/A1/A2，并清零历史误差和输出。
        arm_pid_init_f32(&controller_.pid_position, true);
        arm_pid_init_f32(&controller_.pid_speed, true);
        arm_pid_init_f32(&controller_.pid_torque_d, true);
        arm_pid_init_f32(&controller_.pid_torque_q, true);

        if (!mt6701_->MT6701_Init())
        {
            Init_Failed(motor_init_error_encoder);
            return;
        }
        if (!PWM_Init())
        {
            Init_Failed(motor_init_error_pwm);
            return;
        }
        state = motor_state_calibrating;
        if (!Calibrate_Zero_Angle())
        {
            Init_Failed(motor_init_error_calibration);
            return;
        }
        state = motor_state_initializing;
        Update_Rotor_Angle();
        if (!Current_Sample_Init())
        {
            Init_Failed(motor_init_error_adc);
            return;
        }
        if (!Speed_Init())
        {
            Init_Failed(motor_init_error_speed_timer);
            return;
        }
        // 这里只允许闭环执行，不自动选择控制模式或修改用户 PID 参数。
        state = motor_state_ready;
    }

    void Motor_c::Init_Failed(Motor_Init_Error_t error)
    {
        state = motor_state_init_failed;
        init_error = error;
        Motor_Init_Stop();
    }

    void Motor_c::Set_Motor_PID(
        PID_Config_t position_config,
        PID_Config_t speed_config,
        PID_Config_t torque_d_config,
        PID_Config_t torque_q_config)
    {
        controller_.pid_position.Kp = position_config.Kp;
        controller_.pid_position.Ki = position_config.Ki;
        controller_.pid_position.Kd = position_config.Kd;

        controller_.pid_speed.Kp = speed_config.Kp;
        controller_.pid_speed.Ki = speed_config.Ki;
        controller_.pid_speed.Kd = speed_config.Kd;

        controller_.pid_torque_d.Kp = torque_d_config.Kp;
        controller_.pid_torque_d.Ki = torque_d_config.Ki;
        controller_.pid_torque_d.Kd = torque_d_config.Kd;

        controller_.pid_torque_q.Kp = torque_q_config.Kp;
        controller_.pid_torque_q.Ki = torque_q_config.Ki;
        controller_.pid_torque_q.Kd = torque_q_config.Kd;

        // 更新增益时同步更新 A 系数；false 保留历史状态。应在控制停止时调用。
        arm_pid_init_f32(&controller_.pid_position, false);
        arm_pid_init_f32(&controller_.pid_speed, false);
        arm_pid_init_f32(&controller_.pid_torque_d, false);
        arm_pid_init_f32(&controller_.pid_torque_q, false);
    }


    bool Motor_c::Calibrate_Zero_Angle()
    {
        const uint32_t frame_count_before = mt6701_->valid_frame_count;
        const float zero_angle = Get_Zero_Angle(&mt6701_->encoder_angle);
        if (!mt6701_->HasFreshAngle(encoder_init_timeout_ms) ||
            mt6701_->valid_frame_count == frame_count_before)
        {
            return false;
        }
        rotor_angle_mech_zero = zero_angle;
        return true;
    }

    void Motor_c::Update_Rotor_Angle()
    {
        rotor_angle_mech = mt6701_->encoder_angle - rotor_angle_mech_zero;  //对其实际坐标系真正的0点
        rotor_angle_elec = rotor_angle_mech*POLE_PAIRS;                     //转子电角度 = 转子机械角度×极对数

        /*----------------------换算成角度制--------------------------*/
        ang_mech_zero_deg = rad2deg(rotor_angle_mech_zero);         
        ang_mech_target_deg = rad2deg(controller_.context.position);
        ang_mech_deg = rad2deg(rotor_angle_mech);
        ang_elec_deg = rad2deg(rotor_angle_elec);
    }

 
    void Motor_c::CalcSpeed()
    {
        const float encoder_angle_now = mt6701_->encoder_angle;

        // 首次仅保存角度，等待下一次采样形成有效角度差。
        if (!angle_initialized_)
        {
            encoder_angle_last_ = encoder_angle_now;
            angle_initialized_ = true;
            return;
        }

        float diff_angle = loop_fp32_constrain(encoder_angle_now - encoder_angle_last_, -PI, PI);
        encoder_angle_last_ = encoder_angle_now;
        float _motor_speed = diff_angle * motor_speed_calc_freq * rad2rpm; // 机械转速，单位 RPM
        
        rotor_speed = low_pass_filter(_motor_speed, &speed_filter);
    }

    void Motor_c::CalcCurrent(float motor_i_u , float motor_i_v)
    {
        motor_i_uvw.u = motor_i_u;
        motor_i_uvw.v = motor_i_v;
        motor_i_uvw.w = -(motor_i_u + motor_i_v);


        // Clarke 变换（电流单位：A，假设 i_u + i_v + i_w = 0）：
        // i_alpha = i_u
        // i_beta  = (i_u + 2 * i_v) / sqrt(3)
        arm_clarke_f32(motor_i_uvw.u, motor_i_uvw.v, &motor_i_ab.alpha, &motor_i_ab.beta);
        float sin_value = arm_sin_f32(rotor_angle_elec);
        float cos_value = arm_cos_f32(rotor_angle_elec);
        float _motor_i_d = 0;
        float _motor_i_q = 0;
        arm_park_f32(motor_i_ab.alpha, motor_i_ab.beta, &_motor_i_d, &_motor_i_q, sin_value, cos_value);
   
        motor_i_dq.d = low_pass_filter(_motor_i_d, &id_filter);
        motor_i_dq.q = low_pass_filter(_motor_i_q, &iq_filter);
    }






    void Motor_c::Foc_Step(float d ,  float q , float rotor_rad)
    {

        SVPWM_Calc(rotor_rad,  d, q, &motor_duty.u, &motor_duty.v, &motor_duty.w);
        Set_PWM_Duty(motor_duty.u, motor_duty.v, motor_duty.w);
    }


    float Motor_c::Position_Loop(float rad)
    {
        float diff = loop_fp32_constrain(rad - rotor_angle_mech, -PI, PI );
        return Motor_PIDStep(&controller_.pid_position, diff);
    }

    float Motor_c::Speed_Loop(float speed_rpm)
    {
        float diff = speed_rpm - rotor_speed;
        return Motor_PIDStep(&controller_.pid_speed, diff);
    }

    float Motor_c::Torque_D_Loop(float d)
    {
        float diff = d - motor_i_dq.d / MAX_CURRENT;
        float out = Motor_PIDStep(&controller_.pid_torque_d, diff);
        out = user_val_limit(out, -1.0f, 1.0f); // d 轴调制指令，无量纲
        controller_.pid_torque_d.state[2] = out;
        return out;
    }

    float Motor_c::Torque_Q_Loop(float q)
    {
        float diff = q - motor_i_dq.q / MAX_CURRENT;
        float out = Motor_PIDStep(&controller_.pid_torque_q, diff);
        out = user_val_limit(out, -1.0f, 1.0f); // q 轴调制指令，无量纲
        controller_.pid_torque_q.state[2] = out;
        return out;
    }

    void Motor_c::Position_Control(float rad)
    {
        float d = 0;
        float q = Position_Loop(rad);
        q = user_val_limit(q, -1.0f, 1.0f); // 直接位置控制：位置环输出为 q 轴调制指令
        controller_.pid_position.state[2] = q;
        Foc_Step(d,q,rotor_angle_elec);
    }

    void Motor_c::Speed_Control(float speed)
    {
        float d = 0;
        float q = Speed_Loop(speed);
        q = user_val_limit(q, -1.0f, 1.0f); // 直接速度控制：速度环输出为 q 轴调制指令
        controller_.pid_speed.state[2] = q;
        Foc_Step(d, q, rotor_angle_elec);
    }

    void Motor_c::Torque_Control(float torque_norm_d, float torque_norm_q)
    {
        float d = Torque_D_Loop(torque_norm_d);
        float q = Torque_Q_Loop(torque_norm_q);
        Foc_Step(d, q, rotor_angle_elec);
    }

    void Motor_c::Speed_Torque_Control(float speed_rpm, float max_torque_norm)
    {
        // 串级速度环输出为归一化电流目标，限制在 0～MAX_CURRENT 对应范围内。
        max_torque_norm = user_val_limit(max_torque_norm, 0.0f, 1.0f);
        float torque_norm = Speed_Loop(speed_rpm);
        torque_norm = user_val_limit(torque_norm,- max_torque_norm, max_torque_norm);
        controller_.pid_speed.state[2] = torque_norm;
        Torque_Control(0, torque_norm);

    }

    void Motor_c::Position_Speed_Torque_Control(float position, float max_speed, float max_torque_norm)
    {
        const float speed_limit = max_speed > 0.0f ? max_speed : 0.0f;
        float speed_rpm = Position_Loop(position);
        speed_rpm = user_val_limit(speed_rpm, -speed_limit, speed_limit); // 位置环输出单位 RPM
        controller_.pid_position.state[2] = speed_rpm;
        Speed_Torque_Control(speed_rpm, max_torque_norm);

    }


    void Motor_c::Select_Ctrl_Type()
    {
        switch (controller_.context.type)
        {
        case control_type_position:
        Position_Control(controller_.context.position);
        break;
        case control_type_speed:
        Speed_Control(controller_.context.speed);
        break;
        case control_type_torque:
        Torque_Control(controller_.context.torque_norm_d, controller_.context.torque_norm_q);
        break;
        case control_type_position_speed_torque:
        Position_Speed_Torque_Control(controller_.context.position, controller_.context.max_speed, controller_.context.max_torque_norm);
        break;
        default:
        break;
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
