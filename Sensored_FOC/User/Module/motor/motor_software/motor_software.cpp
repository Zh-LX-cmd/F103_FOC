/**
 * @file motor_software.cpp
 * @brief 此文件夹专门放置电机软件层 只负责收集底层数据并计算电机所需
 * @version 1.0
 */


#include "motor_software.hpp"
#include "motor_software.h"
#include "motor_hardware.hpp"
#include "user_math.h"
#include "foc.h"
#include "config.h"
#include "filter.h"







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
        mt6701_ = MT6701_c::GetInstance();
        
        PWM_Init();  // 启动 TIM1 CH1、CH2、CH3
        Speed_Init();
        mt6701_->MT6701_Init();
    }

 
    void Motor_c::CalcSpeed()
    {
        static float encoder_angle_last = 0;
    
        /******encoder_angle_last默认值是0，不能用于计算，需要赋初值*********/
        static int once = 1;
        if (once)
        {
          once = !once;
          encoder_angle_last = mt6701_->encoder_angle;
        }
        /***************/
        
        float diff_angle = loop_fp32_constrain(mt6701_->encoder_angle - encoder_angle_last, -PI, PI);
        encoder_angle_last = mt6701_->encoder_angle;
        float _motor_speed = diff_angle * motor_speed_calc_freq * rad2rpm; // 机械转速，单位 RPM
        
        speed = low_pass_filter(_motor_speed, speed, filter_alpha);
    }


    void Motor_c::Loop(float angle_deg)
    {

        SVPWM_Calc(deg2rad(angle_deg), 0, 0.5f, &motor_duty.d_u, &motor_duty.d_v, &motor_duty.d_w);
        Set_PWM_Duty(motor_duty.d_u, motor_duty.d_v, motor_duty.d_w);
    }

extern "C" void Motor_Init(void)
{
    Motor_c::GetInstance()->Motor_Init();
}

extern "C" void Motor_Loop(float angle_deg)
{
    Motor_c::GetInstance()->Loop(angle_deg);
}
