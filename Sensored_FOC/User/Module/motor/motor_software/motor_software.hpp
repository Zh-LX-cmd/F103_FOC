#ifndef MOTOR_SOFTWARE_HPP
#define MOTOR_SOFTWARE_HPP

#include "mt6701.hpp"
#include "filter.h"
#include "arm_math.h"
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
    control_type_null,                  // 不进行控制
    control_type_position,              // 位置控制
    control_type_speed,                 // 速度控制
    control_type_torque,                // 力矩控制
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



typedef struct 
{
    Motor_Control_Context_t context ;
    arm_pid_instance_f32 pid_position;
    arm_pid_instance_f32 pid_speed;
    arm_pid_instance_f32 pid_torque_d;
    arm_pid_instance_f32 pid_torque_q;
}Motor_Controller_t;

enum Motor_State_t
{
    motor_state_uninitialized,
    motor_state_initializing,
    motor_state_calibrating,
    motor_state_ready,
    motor_state_init_failed
};

enum Motor_Init_Error_t
{
    motor_init_error_none,
    motor_init_error_encoder,
    motor_init_error_pwm,
    motor_init_error_calibration,
    motor_init_error_adc,
    motor_init_error_speed_timer
};






class Motor_c
{
    public:
        /****弧度制FOC实际使用 *****/
        float rotor_angle_mech = 0 ;       // 编码器角度减零偏，rad；未回绕，可能为负
        float rotor_angle_mech_zero = 0 ;  //转子机械零点对应的角度 单位：弧度
        float rotor_angle_elec = 0 ;       //转子电角度   单位：弧度

        float rotor_speed = 0 ;            //转子速度RPM

        /****角度制调试时观察 *****/
        float ang_mech_target_deg = 0 ;   //转子机械目标角度 
        float ang_mech_deg = 0;           //转子机械角度，单位：°
        float ang_mech_zero_deg = 0;      //转子机械零点对应的角度，单位：°
        float ang_elec_deg = 0;           //转子电角度，单位：°

        LowPassFilter_t speed_filter = {0.0f, 0.0f, 0.5f, false}; // 速度滤波，单位 RPM
        LowPassFilter_t id_filter = {0.0f, 0.0f, 0.1f, false};    // d 轴电流滤波，单位 A
        LowPassFilter_t iq_filter = {0.0f, 0.0f, 0.1f, false};    // q 轴电流滤波，单位 A

        ThreePhase_t motor_duty = {0.0f, 0.0f, 0.0f}; //电机三相占空比
        ThreePhase_t motor_i_uvw = {0.0f, 0.0f, 0.0f}; // 三相电流
        DqAxis motor_i_dq = {0.0f, 0.0f};              // dq 轴电流
        AbAxis motor_i_ab = {0.0f, 0.0f};              // αβ 轴电流

        Motor_Controller_t controller_;         //电机控制结构体
        MT6701_c* mt6701_ = nullptr;
        volatile Motor_State_t state = motor_state_uninitialized;
        volatile Motor_Init_Error_t init_error = motor_init_error_none;
        bool IsReady() const { return state == motor_state_ready; }

        static Motor_c* GetInstance(); 
        void Motor_Init();
        void Set_Motor_PID(
        PID_Config_t position_config,
        PID_Config_t speed_config,
        PID_Config_t torque_d_config,
        PID_Config_t torque_q_config);

        bool Calibrate_Zero_Angle(); // 仅在初始化流程中调用，包含阻塞等待
        void CalcSpeed();
        void CalcCurrent(float motor_i_u , float motor_i_v);
        void Update_Rotor_Angle();
        void Foc_Step(float d ,  float q , float rotor_rad);
        float Position_Loop(float rad);
        float Speed_Loop(float speed_rpm);
        float Torque_D_Loop(float d);
        float Torque_Q_Loop(float q);
        void Position_Control(float rad);
        void Speed_Control(float speed);
        void Torque_Control(float torque_norm_d, float torque_norm_q);
        void Speed_Torque_Control(float speed_rpm, float max_torque_norm);
        void Position_Speed_Torque_Control(float position, float max_speed, float max_torque_norm);
        void Select_Ctrl_Type();
    private:
        float encoder_angle_last_ = 0.0f;
        bool angle_initialized_ = false;
        void Init_Failed(Motor_Init_Error_t error);
        Motor_c();                 //私有化构造函数
        ~Motor_c();

        // 禁用拷贝构造和赋值运算符
        Motor_c(const Motor_c&) = delete;
        Motor_c& operator=(const Motor_c&) = delete;
};







#endif
