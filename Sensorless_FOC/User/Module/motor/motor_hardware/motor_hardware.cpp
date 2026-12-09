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
 #include "../../dwt/dwt_timer.hpp"


/**
 * @brief TIM3 以 4 kHz 启动 SPI；每四次中断按 1 kHz 计算速度。
 */
uint32_t count = 0;
 void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM3)
    {
        MT6701_c::GetInstance()->StartRead();
        Motor_c* instance = Motor_c::GetInstance();
        if (!instance->IsReady())
        {
            return;
        }
        static uint32_t speed_divider = 0;
        if (++speed_divider >= encoder_read_freq / motor_speed_calc_freq)
        {
            speed_divider = 0;
            instance->Calc_Speed();
            count++;
        }
    
    }
}

uint32_t adc_count = 0;

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  DwtTimerScope timer(adc_callback_timing); // 包含中断抢占时间；提前 return 也记录
  if (hadc->Instance == ADC1)
  {
    adc_count++;
    Motor_c* instance = Motor_c::GetInstance();
    if (!instance->IsReady())
    {
        return; // 初始化和零点校准期间不执行闭环，不覆盖对齐占空比
    }
    // 编译期合并 ADC 电压、采样电阻和放大倍数，运行时只需乘法和减法；单位 A。
    constexpr float adc_to_current = ADC_REFERENCE_VOLT / (((1U << ADC_BITS) - 1U) * R_SHUNT * OP_GAIN);
    constexpr float current_offset = ADC_REFERENCE_VOLT * 0.5f / (R_SHUNT * OP_GAIN);
    float i_1 = static_cast<float>(HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1)) * adc_to_current - current_offset;
    float i_2 = static_cast<float>(HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1)) * adc_to_current - current_offset;
    instance->Update_Rotor_Angle();
    instance->Calc_Current(i_1,i_2);
#if MOTOR_FEEDBACK_MODE == MOTOR_FEEDBACK_SENSORLESS
    instance->Update_Sensorless_Observer();
#endif
    instance->Select_Ctrl_Type();
  }
}


/**
 * @brief 封装定时器3的中断
 */
void Speed_Init()
{
    __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
    HAL_TIM_Base_Start_IT(&htim3);
}

/**
 * @brief adc初始化 用于电流采样
 */
void Current_Sample_Init()
{
    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADCEx_Calibration_Start(&hadc2);
    HAL_ADCEx_InjectedStart(&hadc2);
    HAL_ADCEx_InjectedStart_IT(&hadc1);
}


void adc_offset_calibration(float *adc_offset_u,float *adc_offset_v)
{
  size_t adc_offset_calib_count = 512;
  static float adc_offset_sum_u;
  static float adc_offset_sum_v;

  for (size_t i = 0; i < adc_offset_calib_count; i++)
  {
    HAL_ADC_Start(&hadc1);
    HAL_ADC_Start(&hadc2);
    HAL_ADC_PollForConversion(&hadc1, 10);
    HAL_ADC_PollForConversion(&hadc2, 10);
    adc_offset_sum_u += (HAL_ADC_GetValue(&hadc1) * (ADC_REFERENCE_VOLT / (1 << ADC_BITS)) - ADC_REFERENCE_VOLT / 2.0f);
    adc_offset_sum_v += (HAL_ADC_GetValue(&hadc2) * (ADC_REFERENCE_VOLT / (1 << ADC_BITS)) - ADC_REFERENCE_VOLT / 2.0f);
  }
  *adc_offset_u = adc_offset_sum_u / adc_offset_calib_count;
  *adc_offset_v = adc_offset_sum_v / adc_offset_calib_count;
}





/**
 * @brief 获取电机零点对应的角度 
 */

float Get_Zero_Angle(const volatile float *encoder_angle)
{
    Set_PWM_Duty(0.5f, 0.0f, 0.0f);
    HAL_Delay(400);
    const float zero_angle = *encoder_angle;
    Set_PWM_Duty(0.0f, 0.0f, 0.0f);
    return zero_angle;
}


/* ---------------------------------------------------PWM相关函数------------------------------------------------------*/
void PWM_Init(void)
{
    Set_PWM_Duty(0.0f, 0.0f, 0.0f);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}


void Set_PWM_Duty(float d_u, float d_v, float d_w)
{
    d_u = user_val_limit(d_u, 0.0f, 0.9);   //限制占空比小于0.9，给后续ADC采样提供稳定电流时段
    d_v = user_val_limit(d_v, 0.0f, 0.9);
    d_w = user_val_limit(d_w, 0.0f, 0.9);
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, d_u * htim1.Instance->ARR);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, d_v * htim1.Instance->ARR);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, d_w * htim1.Instance->ARR);
    __set_PRIMASK(irq_mask);
}

/* ---------------------------------------------------PWM相关函数------------------------------------------------------*/
