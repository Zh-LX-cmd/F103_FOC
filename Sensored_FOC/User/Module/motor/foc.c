#include "tim.h"
#include "foc.h"
#include "arm_math.h"
#include "user_math.h"
#include <stdbool.h>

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

void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    d = user_val_limit(d, -1.0f, 1.0f);    //限制d轴电流在-1~1之间
    q = user_val_limit(q, -1.0f, 1.0f);    //限制q轴电流在-1~1之间
    //六个扇区向量
    const int v[6][3] = {{1, 0, 0},   
                         {1, 1, 0}, 
                         {0, 1, 0}, 
                         {0, 1, 1}, 
                         {0, 0, 1}, 
                         {1, 0, 1}};   
    // K = 4A + 2B + C  查找表
    const int K_to_sector[] = {4, 6, 5, 5, 3, 1, 2, 2};  
    float sin_phi = arm_sin_f32(phi);
    float cos_phi = arm_cos_f32(phi);
    float alpha = 0;
    float beta = 0;
    //反帕克变换，将d轴和q轴电流转换为α轴和β轴电流 
    /*
        alpha = d * cos_phi - q * sin_phi;
        beta  = d * sin_phi + q * cos_phi;
    */
    arm_inv_park_f32(d, q, &alpha, &beta, sin_phi, cos_phi);

    bool A = beta > 0;
    bool B = fabs(beta) > SQRT3 * fabs(alpha);
    bool C = alpha > 0;

    int K = 4 * A + 2 * B + C;
    int sector = K_to_sector[K];  //扇区

    float t_m = arm_sin_f32(sector * rad60) * alpha - arm_cos_f32(sector * rad60) * beta;                  // 公式：alpha * sin(sector * 60°) - beta * cos(sector * 60°)
    float t_n = beta * arm_cos_f32(sector * rad60 - rad60) - alpha * arm_sin_f32(sector * rad60 - rad60);  // 公式：beta * cos(sector * 60° - 60°) - alpha * sin(sector * 60° - 60°)
    float t_0 = 1 - t_m - t_n;  // 公式：t_0 = 1 - t_m - t_n

    *d_u = t_m * v[sector - 1][0] + t_n * v[sector % 6][0] + t_0 / 2;
    *d_v = t_m * v[sector - 1][1] + t_n * v[sector % 6][1] + t_0 / 2;
    *d_w = t_m * v[sector - 1][2] + t_n * v[sector % 6][2] + t_0 / 2;

}
