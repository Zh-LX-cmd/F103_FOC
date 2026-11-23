#ifndef MOTOR_SOFTWARE_HPP
#define MOTOR_SOFTWARE_HPP

#include "mt6701.hpp"
#include "filter.h"
#include "pid.hpp"
#include "config.h"


typedef struct ThreePhase
{
    float u;
    float v;
    float w;
} ThreePhase_t;

typedef struct
{
    float d;
    float q;
} DqAxis;

typedef struct
{
    float alpha;
    float beta;
} AbAxis;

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
        float rotor_angle_elec = 0 ;       //转子电角度   单位：弧度

        float rotor_speed = 0 ;            //转子速度RPM
        float open_loop_angle_deg = 0.0f; // 开环输出电角度，°，范围 [0, 360)
        uint8_t openloop_dir = 1; // 开环输出方向，1 正转，0 反转
        float openloop_speed_e = 0.0f; // 开环输出速度，单位弧度每秒，正数表示正转，负数表示反转
        float openloop_theta_e = 0.0f; // 开环输出电角度，单位弧度，范围 [0, 2π)
        float openloop_vf_output = 0.0f; // 开环 q 轴电压，以 U_BUS/sqrt(3) 归一化，无量纲
        float openloop_iq_ref = 0.0f; // 开环 q 轴电流参考值，以 MAX_CURRENT 为基准归一化，无量纲

        /****角度制调试时观察 *****/
        float ang_mech_target_deg = 0 ;   //转子机械目标角度 
        float ang_mech_deg = 0;           //转子机械角度，单位：°
        float ang_mech_zero_deg = 0;      //转子机械零点对应的角度，单位：°
        float ang_elec_deg = 0;           //转子电角度，单位：°
        DqAxis motor_i_dq_target = {0.0f, 0.0f}; // 力矩模式 d/q 电流设定目标，单位 A，供与 motor_i_dq 比较

        LowPassFilter_t speed_filter = {0.0f, 0.0f, 0.5f, false}; // 速度滤波，单位 RPM
        LowPassFilter_t id_filter = {0.0f, 0.0f, 0.1f, false};    // d 轴电流滤波，单位 A
        LowPassFilter_t iq_filter = {0.0f, 0.0f, 0.1f, false};    // q 轴电流滤波，单位 A

        ThreePhase_t motor_duty = {0.0f, 0.0f, 0.0f}; //电机三相占空比
        ThreePhase_t motor_i_uvw = {0.0f, 0.0f, 0.0f}; // 三相电流
        DqAxis motor_i_dq = {0.0f, 0.0f};              // dq 轴电流
        AbAxis motor_i_ab = {0.0f, 0.0f};              // αβ 轴电流

        Motor_Controller_t controller_;         //电机控制结构体
        MT6701_c* mt6701_ = nullptr;
        bool IsReady() const { return initialized_; }

        static Motor_c* GetInstance(); 
        void Motor_Init();
        void Set_Motor_PID(
        const PID_c::Config &position_config,
        const PID_c::Config &speed_config,
        const PID_c::Config &torque_d_config,
        const PID_c::Config &torque_q_config);

        void Calibrate_Zero_Angle();
        void CalcSpeed();
        void CalcCurrent(float motor_i_u , float motor_i_v);
        void Update_Rotor_Angle();
        void Foc_Step(float d ,  float q , float rotor_rad);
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
        void Select_Ctrl_Type();
        void Motor_Disable(); // 清零 PWM 和全部 PID 历史，保留增益
    private:
        float park_angle_ = 0.0f; // 最近一次 Park 变换使用的电角度，rad
        float park_sin_ = 0.0f;   // 供同角度反 Park 变换复用
        float park_cos_ = 1.0f;
        bool park_sincos_valid_ = false; // 首次电流计算前不能复用缓存
        float encoder_angle_last_ = 0.0f;
        bool angle_initialized_ = false;
        bool initialized_ = false;
        Motor_c();                 //私有化构造函数
        ~Motor_c();

        // 禁用拷贝构造和赋值运算符
        Motor_c(const Motor_c&) = delete;
        Motor_c& operator=(const Motor_c&) = delete;
};


#endif
