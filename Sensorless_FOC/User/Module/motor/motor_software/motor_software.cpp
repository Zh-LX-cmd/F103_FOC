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
        if (IsReady()) return;
        controller_.context.type = control_type_null;
        controller_.context.position = deg2rad(motor_default_position_deg);
        controller_.context.speed = motor_default_speed_rpm;
        controller_.context.max_speed = motor_max_speed_rpm;
        controller_.context.max_torque_norm = motor_max_torque_norm;
        mt6701_ = MT6701_c::GetInstance();
        angle_initialized_ = false;
        encoder_angle_last_ = 0.0f;
        rotor_speed = 0.0f;
        open_loop_angle_deg = 0.0f;
        speed_filter = {0.0f, 0.0f, speed_filter.alpha, false};
        id_filter = {0.0f, 0.0f, id_filter.alpha, false};
        iq_filter = {0.0f, 0.0f, iq_filter.alpha, false};
        // 保留原增益初值；积分限值单位跟随对应 PID 输出，calc 中还受本次输出上限约束。
        Set_Motor_PID(
            {1.5f, 0.0f, 20.0f, 0},
            {0.001f, 0.00005f, 0.0f, 0.6},
            {1.2f, 0.01f, 0.0f, 0.5},
            {1.2f, 0.01f, 0.0f, 0.5});
        controller_.cascade_pid.pid_position.init(Cascade_PID_Config::position);
        controller_.cascade_pid.pid_speed.init(Cascade_PID_Config::speed);
        controller_.cascade_pid.pid_torque_d.init(Cascade_PID_Config::torque_d);
        controller_.cascade_pid.pid_torque_q.init(Cascade_PID_Config::torque_q);
        Speed_Init(); // 先启动 TIM3，编码器初始化等待和零点校准期间才有新帧
        if (!mt6701_->MT6701_Init()) return;
        PWM_Init();
        Calibrate_Zero_Angle();
        Update_Rotor_Angle();
        Current_Sample_Init();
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

    void Motor_c::Update_Rotor_Angle()
    {
        rotor_angle_mech = loop_fp32_constrain(mt6701_->encoder_angle - rotor_angle_mech_zero, -PI, PI); // 校准位置为 0，机械角范围 [-π, π]
        rotor_angle_elec = rotor_angle_mech*POLE_PAIRS;                     //转子电角度 = 转子机械角度×极对数

        
        controller_.context.position = deg2rad(ang_mech_target_deg); // 将目标角度转换为弧度制
                // 仅换算力矩模式设定值供观察，不参与控制，也不代表串级速度环的动态电流目标。
        controller_.context.torque_norm_d =  motor_i_dq_target.d / MAX_CURRENT;
        controller_.context.torque_norm_q =  motor_i_dq_target.q / MAX_CURRENT;
        /*----------------------换算成角度制--------------------------*/
        ang_mech_zero_deg = rad2deg(rotor_angle_mech_zero);         
        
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
        DwtTimerScope timer(current_calc_timing);
        motor_i_uvw.u = motor_i_u;
        motor_i_uvw.v = motor_i_v;
        motor_i_uvw.w = -(motor_i_u + motor_i_v);


        // Clarke 变换（电流单位：A，假设 i_u + i_v + i_w = 0）：
        // i_alpha = i_u
        // i_beta  = (i_u + 2 * i_v) / sqrt(3)
        arm_clarke_f32(motor_i_uvw.u, motor_i_uvw.v, &motor_i_ab.alpha, &motor_i_ab.beta);
        park_angle_ = rotor_angle_elec;
        park_sin_ = arm_sin_f32(park_angle_);
        park_cos_ = arm_cos_f32(park_angle_);
        park_sincos_valid_ = true;
        float _motor_i_d = 0;
        float _motor_i_q = 0;
        arm_park_f32(motor_i_ab.alpha, motor_i_ab.beta, &_motor_i_d, &_motor_i_q, park_sin_, park_cos_);
   
        motor_i_dq.d = low_pass_filter(_motor_i_d, &id_filter);
        motor_i_dq.q = low_pass_filter(_motor_i_q, &iq_filter);
    }


void Motor_c::Foc_Step(float d ,  float q , float rotor_rad)
    {
        if (!IsReady())
        {
            return;
        }
        {
            DwtTimerScope timer(svpwm_calc_timing);
            // 闭环复用本次 Park 的正余弦；开环角度不同，仍按其输出角度计算。
            if (park_sincos_valid_ && rotor_rad == park_angle_)
                PWM_Calc_SinCos(park_sin_, park_cos_, d, q, &motor_duty.u, &motor_duty.v, &motor_duty.w);
            else
                PWM_Calc(rotor_rad, d, q, &motor_duty.u, &motor_duty.v, &motor_duty.w);
        }
        {
            DwtTimerScope timer(pwm_update_timing);
            Set_PWM_Duty(motor_duty.u, motor_duty.v, motor_duty.w);
        }
    }


    float Motor_c::Position_Loop(float rad, float output_limit)
    {
        float diff = loop_fp32_constrain(rad - rotor_angle_mech, -PI, PI );
        return controller_.pid_position.calc(diff, output_limit);
    }

    float Motor_c::Speed_Loop(float speed_rpm, float output_limit)
    {
        float diff = speed_rpm - rotor_speed;
        return controller_.pid_speed.calc(diff, output_limit);
    }

    float Motor_c::Torque_D_Loop(float d)
    {
        float diff = d - motor_i_dq.d / MAX_CURRENT;
        return controller_.pid_torque_d.calc(diff, motor_max_torque_norm); // d 轴调制指令
    }

    float Motor_c::Torque_Q_Loop(float q)
    {
        float diff = q - motor_i_dq.q / MAX_CURRENT;
        return controller_.pid_torque_q.calc(diff, motor_max_torque_norm); // q 轴调制指令
    }

    void Motor_c::Position_Control(float rad)
    {
        float d = 0;
        float q = Position_Loop(rad, motor_max_torque_norm); // 直接位置环输出为 q 轴调制指令
        Foc_Step(d,q,rotor_angle_elec);
    }

    void Motor_c::Speed_Control(float speed)
    {
        float d = 0;
        float q = Speed_Loop(speed, motor_max_torque_norm); // 直接速度环输出为 q 轴调制指令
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
        float torque_norm = Speed_Loop(speed_rpm, max_torque_norm); // 归一化电流目标
        Torque_Control(0, torque_norm);

    }

    void Motor_c:: Position_Speed_Torque_Control(float position, float max_speed, float max_torque_norm)
    {
        const float speed_limit = max_speed > 0.0f ? max_speed : 0.0f;
        // 此模式四个 PID 均使用独立配置和历史，不调用其他模式共用的环路。
        Cascade_PID_t &pid = controller_.cascade_pid;
        const float position_error = loop_fp32_constrain(position - rotor_angle_mech, -PI, PI);
        const float speed_rpm = pid.pid_position.calc(position_error, speed_limit);
        const float torque_limit = user_val_limit(max_torque_norm, 0.0f, 1.0f);
        const float torque_norm = pid.pid_speed.calc(speed_rpm - rotor_speed, torque_limit);
        const float d = pid.pid_torque_d.calc(-motor_i_dq.d / MAX_CURRENT, motor_max_torque_norm);
        const float q = pid.pid_torque_q.calc(torque_norm - motor_i_dq.q / MAX_CURRENT, motor_max_torque_norm);
        Foc_Step(d, q, rotor_angle_elec);

    }


    void Motor_c::Openloop_VF_Control()
    {
        DwtTimerScope timer(open_loop_vf_timing);
        // 固定每秒递增 360° 电角度，不使用编码器角度或 PID 计算输出。
        if (openloop_dir == 1)
        openloop_speed_e += OPENLOOP_ACC_E * MOTOR_ADC_DT; //\omega=\omega+acc*\Delta t
        else
            openloop_speed_e -= OPENLOOP_ACC_E * MOTOR_ADC_DT;
        openloop_speed_e = user_val_limit(openloop_speed_e, -OPENLOOP_MAX_SPEED_E, OPENLOOP_MAX_SPEED_E);

        openloop_theta_e += openloop_speed_e * MOTOR_ADC_DT; // 积分出转子角度
        openloop_theta_e = loop_fp32_constrain(openloop_theta_e , 0 ,2*PI);

        float K = 0;
        if (openloop_dir == 1)
            K = OPENLOOP_VF_K;
        else
            K = -OPENLOOP_VF_K;

        openloop_vf_output = (K + PHI_F * openloop_speed_e) / (U_BUS / SQRT3); // u_q=K+\omega\psi_f
        openloop_vf_output = user_val_limit(openloop_vf_output,- motor_max_torque_norm, motor_max_torque_norm); // 限幅在 0～1
        Foc_Step(0.0f, openloop_vf_output, openloop_theta_e);
    }


    void Motor_c::Openloop_IF_Control()
    {
        DwtTimerScope timer(open_loop_If_timing);
        // 固定每秒递增 360° 电角度，不使用编码器角度或 PID 计算输出。
        if (openloop_dir == 1)
        openloop_speed_e += OPENLOOP_ACC_E * MOTOR_ADC_DT; //\omega=\omega+acc*\Delta t
        else
            openloop_speed_e -= OPENLOOP_ACC_E * MOTOR_ADC_DT;
        openloop_speed_e = user_val_limit(openloop_speed_e, -OPENLOOP_MAX_SPEED_E, OPENLOOP_MAX_SPEED_E);

        openloop_theta_e += openloop_speed_e * MOTOR_ADC_DT; // 积分出转子角度
        openloop_theta_e = loop_fp32_constrain(openloop_theta_e , 0 ,2*PI);

        
       // IF目标电流逐渐爬升
        if (openloop_dir == 1)
            openloop_iq_ref += (OPENLOOP_IF_ACC / MAX_CURRENT) * MOTOR_ADC_DT;
        else
            openloop_iq_ref -= (OPENLOOP_IF_ACC / MAX_CURRENT) * MOTOR_ADC_DT;


        openloop_iq_ref = user_val_limit(openloop_iq_ref,- OPENLOOP_IF_IQ_MAX / MAX_CURRENT, OPENLOOP_IF_IQ_MAX / MAX_CURRENT); // 限幅在 0～1

        float d = Torque_D_Loop(0.0f);
        float q = Torque_Q_Loop(openloop_iq_ref);
        Foc_Step(d, q, openloop_theta_e);
    }

    void Motor_c::Motor_Disable()
    {
        Set_PWM_Duty(0.0f, 0.0f, 0.0f);
        motor_duty = {0.0f, 0.0f, 0.0f};
        open_loop_angle_deg = 0.0f;
        openloop_speed_e = 0.0f;
        openloop_theta_e = 0.0f;
        openloop_vf_output = 0.0f;
        // 清空位置式 PID 的积分、历史误差和输出，保留各自 config。
        controller_.pid_position.init();
        controller_.pid_speed.init();
        controller_.pid_torque_d.init();
        controller_.pid_torque_q.init();
        controller_.cascade_pid.pid_position.init();
        controller_.cascade_pid.pid_speed.init();
        controller_.cascade_pid.pid_torque_d.init();
        controller_.cascade_pid.pid_torque_q.init();
    }

    void Motor_c::Select_Ctrl_Type()
    {
        if (!IsReady()) return;
        switch (controller_.context.type)
        {
        case control_type_openloop_vf:
            Openloop_VF_Control();
            break;
        case control_type_openloop_If:
            Openloop_IF_Control();
            break;
        case control_type_position:
            Position_Control(controller_.context.position);
            break;
        case control_type_speed:
            Speed_Control(controller_.context.speed);
            break;
        case control_type_torque:
            Torque_Control(controller_.context.torque_norm_d, controller_.context.torque_norm_q);
            break;
        case control_type_speed_torque:
            Speed_Torque_Control(controller_.context.speed, controller_.context.max_torque_norm);
            break;
        case control_type_position_speed_torque:
            Position_Speed_Torque_Control(controller_.context.position, controller_.context.max_speed, controller_.context.max_torque_norm);
            break;
        case control_type_null:
        default:
            Motor_Disable();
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



