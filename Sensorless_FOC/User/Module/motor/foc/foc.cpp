#include <math.h>
#include "foc.hpp"
#include "arm_math.h"
#include "user_math.h"
#include <stdbool.h>



/**
 * @brief 通过逆 Park 变换和相邻电压矢量作用时间计算三相 SVPWM 占空比。
 * @param phi dq 坐标系相对 alpha-beta 坐标系的电角度，单位 rad。
 * @param d d 轴电压，以 Vdc/sqrt(3) 为基准归一化。
 * @param q q 轴电压，与 d 使用相同基准。
 * @param d_u 输出 U 相上桥臂占空比的指针。
 * @param d_v 输出 V 相上桥臂占空比的指针。
 * @param d_w 输出 W 相上桥臂占空比的指针。
 * @note 输入须为有限值，输出指针须有效。sqrt(d*d+q*q) <= 1 时，
 *       全角度处于线性调制范围，理想输出为 [0,1]（浮点计算可能略有误差）。
 *       幅值 1 对应基波相电压峰值 Vdc/sqrt(3)，SPWM 的上限则为 Vdc/2。
 *       当前仅分别限制 d、q 到 [-1,1]，未进行矢量幅值及输出占空比限幅；
 *       分别限幅不能保证总幅值 <= 1，调用者须保证该条件，避免过调制。
 */
void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    SVPWM_Calc_SinCos(arm_sin_f32(phi), arm_cos_f32(phi), d, q, d_u, d_v, d_w);
}

/**
 * @brief 已知电角度正余弦时计算 SVPWM，复用 Park 变换结果，避免重复查表。
 * @param sin_phi 电角度的正弦值。
 * @param cos_phi 同一电角度的余弦值，应满足 sin_phi^2+cos_phi^2 约为 1。
 * @note d、q 及三相输出指针的含义、输入范围与 SVPWM_Calc 相同。
 */
void SVPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    // 将 dq 矢量幅值限制到 1，同比分配 d、q，保持电压矢量方向。
    float magnitude = hypotf(d, q);
    if (magnitude > 1.0f)
    {
        d /= magnitude;
        q /= magnitude;
    }
    // 六个非零电压矢量对应的上桥臂开关状态，1 表示上管导通。
    const int v[6][3] = {{1, 0, 0},   
                         {1, 1, 0}, 
                         {0, 1, 0}, 
                         {0, 1, 1}, 
                         {0, 0, 1}, 
                         {1, 0, 1}};   
    // K = 4A + 2B + C  查找表
    const int K_to_sector[] = {4, 6, 5, 5, 3, 1, 2, 2};  
    float alpha = 0;
    float beta = 0;
    // 反 Park 变换：将 dq 调制指令转换到静止 αβ 坐标系，phi 单位 rad
    /*
        alpha = d * cos_phi - q * sin_phi;
        beta  = d * sin_phi + q * cos_phi;
    */
    arm_inv_park_f32(d, q, &alpha, &beta, sin_phi, cos_phi);

    bool A = beta > 0;
    bool B = fabsf(beta) > SQRT3 * fabsf(alpha);
    bool C = alpha > 0;

    int K = 4 * A + 2 * B + C;
    int sector = K_to_sector[K];  //扇区

    // 下标 0～6 对应 0°～360°，替代每周期四次固定扇区角的三角函数计算。
    static const float sin_sector[7] = {0.0f, 0.8660254037844386f, 0.8660254037844386f,
                                      0.0f, -0.8660254037844386f, -0.8660254037844386f, 0.0f};
    static const float cos_sector[7] = {1.0f, 0.5f, -0.5f, -1.0f, -0.5f, 0.5f, 1.0f};
    // t_m、t_n：所在扇区两个相邻非零矢量的作用时间 / PWM 周期。
    float t_m = sin_sector[sector] * alpha - cos_sector[sector] * beta;
    float t_n = beta * cos_sector[sector - 1] - alpha * sin_sector[sector - 1];
    float t_0 = 1 - t_m - t_n;  // 零矢量总作用时间 / PWM 周期，三者之和为 1

    // 将零矢量时间均分给 000、111，得到各上桥臂导通时间比例。
    *d_u = t_m * v[sector - 1][0] + t_n * v[sector % 6][0] + t_0 / 2;
    *d_v = t_m * v[sector - 1][1] + t_n * v[sector % 6][1] + t_0 / 2;
    *d_w = t_m * v[sector - 1][2] + t_n * v[sector % 6][2] + t_0 / 2;

}



/**
 * @brief SPWM，参数顺序、指针输出与 SVPWM_Calc 一致。
 * @param phi 电角度，单位 rad。
 * @param d d 轴电压，以 Vdc/sqrt(3) 为基准归一化。
 * @param q q 轴电压，与 d 使用相同基准。
 * @note 输入须为有限值，输出指针须有效；幅值超过 sqrt(3)/2 时同比例缩小。
 *       输出为 [0,1] 三相上桥臂占空比。
 */
void SPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    SPWM_Calc_SinCos(arm_sin_f32(phi), arm_cos_f32(phi), d, q, d_u, d_v, d_w);
}

// sin_phi、cos_phi 来自同一电角度，可复用 Park 变换结果。
void SPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q,
                     float *d_u, float *d_v, float *d_w)
{
    const float limit = SQRT3 * 0.5f;
    float magnitude = hypotf(d, q);      //sqrtf(d * d + q * q);
    if (magnitude > limit)
    {
        float scale = limit / magnitude;
        d *= scale;
        q *= scale;
    }
    float alpha, beta;
    arm_inv_park_f32(d, q, &alpha, &beta, sin_phi, cos_phi);
    // 等幅值 Clarke 逆变换，三相电压以 Vdc/sqrt(3) 归一化。
    float u = alpha;
    float v = (SQRT3 * beta - alpha) * 0.5f;
    float w = -(SQRT3 * beta + alpha) * 0.5f;
    // 电压除以 Vdc 后加 50% 偏置，限幅消除浮点舍入越界。
    *d_u = user_val_limit(0.5f + u / SQRT3, 0.0f, 1.0f);
    *d_v = user_val_limit(0.5f + v / SQRT3, 0.0f, 1.0f);
    *d_w = user_val_limit(0.5f + w / SQRT3, 0.0f, 1.0f);
}

void PWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
#if FOC_PWM_MODE == FOC_PWM_SPWM
    SPWM_Calc(phi, d, q, d_u, d_v, d_w);
#else
    SVPWM_Calc(phi, d, q, d_u, d_v, d_w);
#endif
}

void PWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q,
                    float *d_u, float *d_v, float *d_w)
{
#if FOC_PWM_MODE == FOC_PWM_SPWM
    SPWM_Calc_SinCos(sin_phi, cos_phi, d, q, d_u, d_v, d_w);
#else
    SVPWM_Calc_SinCos(sin_phi, cos_phi, d, q, d_u, d_v, d_w);
#endif
}


