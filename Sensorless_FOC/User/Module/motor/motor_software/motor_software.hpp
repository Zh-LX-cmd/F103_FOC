#ifndef MOTOR_SOFTWARE_HPP
#define MOTOR_SOFTWARE_HPP

#include <stdint.h>

#include "mt6701.hpp"
#include "filter.h"
#include "pid.hpp"
#include "config.h"
#include "foc.hpp"




typedef enum
{
    control_type_null,                  // 无力模式：三相占空比清零，清空 PID 历史
    control_type_openloop_vf,             // 开环VF强托
    control_type_openloop_If,            // 开环IF强托
    control_type_position,              // 位置控制
    control_type_speed,                 // 速度控制
    control_type_torque,                // 力矩控制
    control_type_speed_torque,          // 速度-力矩串级控制
    control_type_position_speed_torque, // 位置-速度-力矩控制
} Motor_Control_Type;



typedef struct
{
    Motor_Control_Type type;
    float position;        // 目标角度，单位rad
    float speed;           // 目标机械速度，单位 RPM
    float torque_norm_d;   // 目标d轴强度，0~1
    float torque_norm_q;   // 目标q轴强度，0~1
    float max_speed;       // 串级控制时的最大机械速度，单位 RPM
    float max_torque_norm; // 串级控制时的最大q轴力矩，0~1
} Motor_Control_Context_t;


struct Cascade_PID_t
{
    PID_c pid_position;
    PID_c pid_speed;
    PID_c pid_torque_d;
    PID_c pid_torque_q;
};

typedef struct 
{
    Motor_Control_Context_t context ;
    PID_c pid_position;
    PID_c pid_speed;
    PID_c pid_torque_d;
    PID_c pid_torque_q;
    Cascade_PID_t cascade_pid; // 仅位置-速度-力矩模式使用，配置和历史均独立
}Motor_Controller_t;

 

class Motor_c
{
    public:
        /****弧度制FOC实际使用 *****/
        float rotor_angle_mech = 0 ;       // 相对校准零点的机械角，rad，范围 [-π, π]
        float rotor_angle_mech_zero = 0 ;  //转子机械零点对应的角度 单位：弧度
        float rotor_angle_elec = 0 ;       // 编码器电角度，rad，回绕到 [0, 2π]，ADC 周期更新
        float sensorless_theta_error = 0.0f; // PLL减编码器的最短电角度差，rad，[-π, π]
        float rotor_speed = 0 ;            // 常规速度反馈，RPM，无感模式下为 PLL 估计转速
        float encoder_speed = 0.0f;        // 编码器机械速度，RPM，两种反馈模式下均更新，供对比
        float speed_ramp_rpm = 0.0f;       // 无感双环斜坡后的机械速度目标，RPM
        /****角度制调试时观察 *****/
        float ang_mech_target_deg = 0 ;   //转子机械目标角度 
        float ang_mech_deg = 0;           //转子机械角度，单位：°
        float ang_mech_zero_deg = 0;      //转子机械零点对应的角度，单位：°
        float ang_elec_deg = 0;           //转子电角度，单位：°
        /**********开环使用的*************/
        int8_t openloop_dir = 1; // 开环输出方向，仅取 +1 正转、-1 反转
        float openloop_speed_e = 0.0f; // 开环输出速度，单位弧度每秒，正数表示正转，负数表示反转
        float openloop_theta_e = 0.0f; // 开环输出电角度，单位弧度，范围 [0, 2π)
        float openloop_vf_output = 0.0f; // 开环 q 轴电压，以 U_BUS/sqrt(3) 归一化，无量纲
        float openloop_iq_ref = 0.0f; // 开环 q 轴目标电流，A


        /*************查表使用的索引****************/
        int16_t control_angle_index = 0;  //电角度查表使用的索引，范围 0~2047 对应角度0~2π

        DqAxis motor_i_dq_target = {0.0f, 0.0f}; // 独立力矩模式 d/q 电流设定目标，单位 A，供与 motor_i_dq 比较
        LowPassFilter_t speed_filter = {0.0f, 0.0f, 0.5f, false}; // 速度滤波，单位 RPM
        LowPassFilter_t id_filter = {0.0f, 0.0f, 0.1f, false};    // d 轴电流滤波，单位 A
        LowPassFilter_t iq_filter = {0.0f, 0.0f, 0.1f, false};    // q 轴电流滤波，单位 A

        ThreePhase_t motor_duty = {0.0f, 0.0f, 0.0f}; //电机三相占空比
        ThreePhase_t motor_i_uvw = {0.0f, 0.0f, 0.0f}; // 三相电流
        ThreePhase_t adc_offset = {0.0f, 0.0f, 0.0f}; // 三相电流采样偏置  实际只用uv
        DqAxis motor_i_dq = {0.0f, 0.0f};              // dq 轴电流
        AbAxis motor_i_ab = {0.0f, 0.0f};              // αβ 轴电流
        AbAxis motor_u_ab = {0.0f, 0.0f};              // αβ 轴电压


        Motor_Controller_t controller_;         //电机控制结构体
        MT6701_c* mt6701_ = nullptr;
        Foc_c* foc_ = nullptr; // 初始化阶段创建，控制回调复用
        bool IsReady() const { return initialized_; }

        static Motor_c* GetInstance(); 
        void Motor_Init();
        void Set_Motor_PID(
        const PID_c::Config &position_config,
        const PID_c::Config &speed_config,
        const PID_c::Config &torque_d_config,
        const PID_c::Config &torque_q_config);

        void Calibrate_Zero_Angle();
        void Calc_Speed();
        void Calc_Current(float motor_i_u , float motor_i_v);
        void Calc_Current_Clarke(float motor_i_u, float motor_i_v);
        void Calc_Current_Park(); // 观测器更新后选角，Park 与 PWM 共用本周期新角度
        void Calc_UV_Alpha_Beta();
        void Update_Sensorless_Observer(); // 每个 ADC 周期一次，使用上一周期输出电压
        void Update_Rotor_Data();
        void Update_Debug_Angles(); // 主循环低频更新角度制显示，不参与控制
        void Foc_Step(float d, float q); // 复用本周期电流 Park 的角度索引与正余弦
        void Switch_To_Sensorless_ClosedLoop();
        void Check_Smo_Lose(); // 无感闭环进入 500 ms 后检测失锁，异常时停机
        void Update_Control_Angle(); // 仅选择控制角度并查表，停机时仍供电流计算使用
        
        float Position_Loop(float rad, float output_limit);
        float Speed_Loop(float speed_rpm, float output_limit);
        float Torque_D_Loop(float d);
        float Torque_Q_Loop(float q);
        void Position_Control(float rad);
        void Speed_Control(float speed);
        void Torque_Control(float torque_norm_d, float torque_norm_q);
        void Openloop_VF_Control();
        void Openloop_IF_Control();
        void Speed_Torque_Control(float speed_rpm, float max_torque_norm);
        void Position_Speed_Torque_Control(float position, float max_speed, float max_torque_norm);
        void Handle_Control_Mode_Change(); // 模式切换时复位相关控制状态并同步电流反馈
        void Select_Ctrl_Type();
        void Motor_Disable(); // 每次保持零 PWM，进入停机时清零 PID 和开环状态
    private:
        float Speed_Loop(float speed_rpm, float output_limit, PID_c &pid);
        void Speed_Torque_Control(float speed_rpm, float max_torque_norm, Cascade_PID_t &pid);
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
        void Apply_VF_Voltage_Handoff(float torque_norm);
        DqAxis vf_voltage_offset_ = {0.0f, 0.0f}; // 积分限幅后需临时补足的归一化电压
        uint32_t vf_voltage_handoff_steps_left_ = 0U;
#endif
        uint32_t speed_loop_divider_ = 0;
        bool stop_state_reset_ = false; // 本次停机已完成清理；恢复控制输出后重新置 false
        bool sensorless_restart_pending_ = true;
        uint32_t smo_ready_check_tick_ = 0; // 交接就绪判断的1ms时基
        uint32_t smo_ready_start_tick_ = 0; // 连续满足就绪条件的起始时刻
        bool smo_ready_started_ = false;
        uint32_t sensorless_closedloop_tick_ = 0;
        uint32_t smo_check_tick_ = 0; // 失锁滤波的 1 ms 调度时基
        bool smo_check_started_ = false;
        
        Motor_Control_Type last_control_type_ = control_type_null; // 上一拍执行的控制模式
        float park_sin_ = 0.0f;   // 供同角度反 Park 变换复用
        float park_cos_ = 1.0f;
        bool park_sincos_valid_ = false; // 首次电流计算前不能复用缓存
        float encoder_angle_last_ = 0.0f;
        bool angle_initialized_ = false;
        bool initialized_ = false;
        bool encoder_init_ok_ = false; // 编码器初始化结果，与总就绪状态一起观察
        bool adc_offset_ready_ = false; // 初始化等待零偏采集的结果；超时为 false
        Motor_c();                 //私有化构造函数
        ~Motor_c();

        // 禁用拷贝构造和赋值运算符
        Motor_c(const Motor_c&) = delete;
        Motor_c& operator=(const Motor_c&) = delete;
};


#endif
