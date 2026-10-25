/**
 * @file motor_hardware.c
 * @brief 此文件夹专门放置电机底层实现与电机计算分开，以方便之后电机底层替换只需要改接口不需要动到上层计算 
 * @version 1.0
 */

 #include "tim.h"
 #include "adc.h"
 #include "motor_hardware.hpp"
 #include "motor_software.hpp"
 #include "user_math.h"


/**
 * @brief 定时器3中断 与motor_speed_calc_freq频率保持一致 用于计算速度
 */
uint32_t count = 0;
 void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        Motor_c* instance = Motor_c::GetInstance();
        instance->CalcSpeed();
        count++;
    
    }
}


/**
 * @brief 封装定时器3的中断
 */
void Speed_Init()
{
    HAL_TIM_Base_Start_IT(&htim3);
}


void Current_Sample_Init()
{
    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADCEx_Calibration_Start(&hadc2);
    HAL_ADCEx_InjectedStart_IT(&hadc1);
    HAL_ADCEx_InjectedStart(&hadc2);
}



/* ---------------------------------------------------PWM相关函数------------------------------------------------------*/
void PWM_Init(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}


void Set_PWM_Duty(float d_u, float d_v, float d_w)
{
    d_u = user_val_limit(d_u, 0.0f, 0.9);   //限制占空比小于0.9，给后续ADC采样提供稳定电流时段
    d_v = user_val_limit(d_v, 0.0f, 0.9);
    d_w = user_val_limit(d_w, 0.0f, 0.9);
    __disable_irq();                        //关闭中断 防止三相占空比更新不同步
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, d_u * htim1.Instance->ARR);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, d_v * htim1.Instance->ARR);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, d_w * htim1.Instance->ARR);
    __enable_irq();
}

/* ---------------------------------------------------PWM相关函数------------------------------------------------------*/