/**
 * @file motor_hardware.c
 * @brief 此文件夹专门放置电机底层实现与电机计算分开，以方便之后电机底层替换只需要改接口不需要动到上层计算 
 * @version 1.0
 */

 #include "tim.h"
 #include "adc.h"
 #include "motor_hardware.hpp"
 #include "motor_software.hpp"
 #include "config.h"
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
        if (!instance->IsReady())
        {
            return;
        }
        instance->CalcSpeed();
        count++;
    
    }
}


void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    Motor_c* instance = Motor_c::GetInstance();
    if (!instance->IsReady())
    {
        return; // 初始化和零点校准期间不执行闭环，不覆盖对齐占空比
    }
    float u_1 = ADC_REFERENCE_VOLT * ((float)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1) / ((1 << ADC_BITS) - 1) - 0.5f);
    float u_2 = ADC_REFERENCE_VOLT * ((float)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1) / ((1 << ADC_BITS) - 1) - 0.5f);
    float i_1= u_1 / R_SHUNT / OP_GAIN;
    float i_2 = u_2 / R_SHUNT / OP_GAIN;
    instance->Update_Rotor_Angle();
    instance->CalcCurrent(i_1,i_2);
    instance->Select_Ctrl_Type();
  }
}



/**
 * @brief 封装定时器3的中断
 */
bool Speed_Init()
{
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
    return HAL_TIM_Base_Start_IT(&htim3) == HAL_OK;
}

/**
 * @brief adc初始化 用于电流采样
 */
bool Current_Sample_Init()
{
    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2) != HAL_OK)
    {
        return false;
    }
    // 双 ADC 同步模式先准备从 ADC，再启用主 ADC 的触发和完成中断。
    if (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK)
    {
        return false;
    }
    return HAL_ADCEx_InjectedStart_IT(&hadc1) == HAL_OK;
}

void Motor_Init_Stop()
{
    HAL_TIM_Base_Stop_IT(&htim3);
    HAL_ADCEx_InjectedStop_IT(&hadc1);
    HAL_ADCEx_InjectedStop(&hadc2);
    Set_PWM_Duty(0.0f, 0.0f, 0.0f);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);
}

/**
 * @brief 获取电机零点对应的角度 
 */

float Get_Zero_Angle(const volatile float *encoder_angle)
{   
    float rotor_zero_angle = 0.0f ;
    Set_PWM_Duty(0.5, 0, 0);              // 生成SVPWM模型中的基础矢量1，即对应转子零度位置
    HAL_Delay(400);                              // 保持一会，转子吸引过来需要时间
    rotor_zero_angle = *encoder_angle;
    Set_PWM_Duty(0, 0, 0);                // 松开电机
    HAL_Delay(10);
    return rotor_zero_angle;
}



/* ---------------------------------------------------PWM相关函数------------------------------------------------------*/
bool PWM_Init(void)
{
    Set_PWM_Duty(0.0f, 0.0f, 0.0f);
    return HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) == HAL_OK &&
           HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) == HAL_OK &&
           HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) == HAL_OK;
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
