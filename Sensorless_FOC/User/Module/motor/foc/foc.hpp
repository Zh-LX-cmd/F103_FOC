#ifndef FOC_HPP
#define FOC_HPP

#include "filter.h"
#include "pid.hpp"
#include "config.h"

#define FOC_PWM_SPWM 0
#define FOC_PWM_SVPWM 1
// 修改此宏后重新编译；默认使用 SPWM。
#ifndef FOC_PWM_MODE
#define FOC_PWM_MODE FOC_PWM_SVPWM
#endif
#if FOC_PWM_MODE != FOC_PWM_SPWM && FOC_PWM_MODE != FOC_PWM_SVPWM
#error "Invalid FOC_PWM_MODE"
#endif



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

// 每次交接就绪检查结束时更新，供 Ozone 查看未满足的条件。
struct Smo_Ready_Check_t
{
    float openloop_rpm = 0.0f;
    float estimated_rpm = 0.0f; // 滤波后的估计机械速度，RPM
    float speed_error_rpm = 0.0f; // estimated_rpm - openloop_rpm，保留正负
    float phase_error = 0.0f; // 先取绝对值再滤波的鉴相误差，无量纲
    bool speed_ready = false; // 开环速度达到配置的RPM门槛
    bool direction_ready = false; // 开环与估计速度同方向
    bool speed_error_ready = false; // 速度偏差不超过80RPM
    bool phase_error_ready = false; // 鉴相误差不超过门槛
    bool ready = false; // 上述条件全部通过；持续时间由 Motor_c 单独判断
};


//无感控制状态机
typedef enum
{
    sensorless_control_state_null,      // 初始阶段
    sensorless_control_state_d,         // d轴对齐阶段
    sensorless_control_state_openloop,  // 开环拖动阶段
    sensorless_control_state_closeloop, // 无感闭环阶段
} sensorless_control_state_t;



class Foc_c
{
    public:

        static Foc_c* GetInstance();

        // 最近一次调制结果，供曲线观察；电压均以 Vdc/sqrt(3) 归一化，无量纲。
        float requested_d = 0.0f;                    // 限幅前电压
        float requested_q = 0.0f;
        float voltage_d = 0.0f;                      // 限幅后电压
        float voltage_q = 0.0f;
        float voltage_limit = 0.0f;                  // 限幅阈值，SPWM 0.69、SVPWM 0.8
        float magnitude = 0.0f;                      // 最近一次超限时的限幅前幅值，未超限时保留旧值
        float magnitude_squared = 0.0f;              // 限幅前幅值平方，每次更新
        float scale = 1.0f;                          // 限幅比例，1 表示未缩放，<1 表示已缩放
        int pwm_mode = FOC_PWM_MODE; 
        float sin_value = 0.0f;
        float cos_value = 1.0f;
        float alpha = 0.0f;                          // Clarke 逆变换结果
        float beta = 0.0f;

        float duty_u = 0.0f; // 调制占空比，尚未量化为 CCR
        float duty_v = 0.0f;
        float duty_w = 0.0f;

        sensorless_control_state_t sensorless_control_state  = sensorless_control_state_null;           // 无感控制状态机
        
        /********SPWM使用的*******/
        float u = 0.0f;                             // SPWM 逆 Clarke 结果；SVPWM 下不使用，置零
        float v = 0.0f;
        float w = 0.0f;

        /********SVPWM使用的*******/
        int sector = 0;                             // SVPWM 扇区 1～6；SPWM 下不使用，置零
        float t_m = 0.0f;                           // 矢量作用时间/PWM周期
        float t_n = 0.0f;
        float t_0 = 0.0f;

        /************滑膜观测器************/
        float smo_i_decay = 0.0f;                            // 电流衰减系数    上一时刻的估计电流保留多少
        float smo_i_drive_gain = 0.0f;                       // 电压输入增益	输入电压对下一时刻估计电流产生多大影响
        AbAxis smo_z_ab = {0.0f, 0.0f};                            // αβ 轴上根据电流误差计算的“校正电压”，单位是 V
        AbAxis smo_hat_i_ab = {0.0f, 0.0f};                // 滑膜观测器估计的电流
        AbAxis smo_tilde_i_ab = {0.0f, 0.0f};              // 滑膜观测器电流误差
        AbAxis smo_hat_e_ab = {0.0f, 0.0f};                      // 滑膜观测器估计的αβ 轴反电动势
        DqAxis smo_hat_e_dq = {0.0f, 0.0f};                      // 滑膜观测器估计的dq反电动势
        DqAxis smo_check_e_dq = {0.0f, 0.0f}; // 失锁检测用滤波反电动势，V
        unsigned int smo_lose_reason = 0U; // 停机原因：1=|Ed|过大，2=|Eq|不足，3=两者同时发生；重启清零
        DqAxis smo_lose_e_dq = {0.0f, 0.0f}; // 触发失锁时的滤波反电动势快照，V
        float smo_lose_speed_e = 0.0f; // 触发失锁时的 PLL 电角速度，rad/s
        LowPassFilter_t smo_ready_speed_filter = {0.0f, 0.0f, SMO_READY_FILTER_ALPHA, false}; // 机械速度，RPM
        Smo_Ready_Check_t smo_ready_check;
        LowPassFilter_t smo_ready_error_filter = {0.0f, 0.0f, SMO_READY_FILTER_ALPHA, false}; // 鉴相误差先取绝对值再滤波
        LowPassFilter_t smo_check_d_filter = {0.0f, 0.0f, 0.005f, false};
        LowPassFilter_t smo_check_q_filter = {0.0f, 0.0f, 0.005f, false};
        LowPassFilter_t smo_e_alpha_filter = {0.0f, 0.0f, 0.33f, false}; // α 轴独立状态，电压单位 V
        LowPassFilter_t smo_e_beta_filter = {0.0f, 0.0f, 0.33f, false};  // β 轴独立状态，电压单位 V


        /************PLL锁相环************/
        float pll_hat_theta_e = 0.0f;                            // PLL估计电角度
        float pll_hat_speed_e = 0.0f;                            // PLL 积分估计的电角速度，rad/s
        float pll_theta_err   = 0.0f;                            // PLL电角度误差
        PID_c pll_pid; // PLL 专用 PI：误差无量纲，输出和积分状态单位 rad/s

 
        // 原地限幅并返回比例；SPWM 0.69、SVPWM 0.8，匹配占空比上限 0.9。
        float PWM_Limit_Voltage(float *d, float *q, int mode);
        void PWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
        void PWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);
        void SPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
        void SPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);
        void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
        void SVPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);
        /**********滑膜观测器**********/
        void Smo_Var_Init();
        bool SMO_Is_Ready(float openloop_speed_e); // 输入rad/s；主循环每1ms调用，只更新就绪判断滤波
        bool SMO_Check_Lose(bool record_fault = true); // 等待期仍滤波，但不记录为停机故障
        void Smo(AbAxis motor_i_ab , AbAxis motor_u_ab);
        /************PLL锁相环************/
        void PLL();
        void PLL_SinCos(float sin_theta, float cos_theta); // 复用同一估计电角度的正余弦

    private:
        Foc_c();                 //私有化构造函数
        ~Foc_c();

        // 禁用拷贝构造和赋值运算符
        Foc_c(const Foc_c&) = delete;
        Foc_c& operator=(const Foc_c&) = delete;
};







#endif 


