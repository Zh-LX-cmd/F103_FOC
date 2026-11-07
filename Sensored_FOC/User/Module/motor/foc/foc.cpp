#include <math.h>
#include "foc.hpp"
#include "arm_math.h"
#include "user_math.h"
#include <stdbool.h>



void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    SVPWM_Calc_SinCos(arm_sin_f32(phi), arm_cos_f32(phi), d, q, d_u, d_v, d_w);
}

void SVPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    d = user_val_limit(d, -1.0f, 1.0f);    // 归一化 d 轴调制指令，无量纲
    q = user_val_limit(q, -1.0f, 1.0f);    // 归一化 q 轴调制指令，无量纲
    //六个扇区向量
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
    float t_m = sin_sector[sector] * alpha - cos_sector[sector] * beta;
    float t_n = beta * cos_sector[sector - 1] - alpha * sin_sector[sector - 1];
    float t_0 = 1 - t_m - t_n;  // 公式：t_0 = 1 - t_m - t_n

    *d_u = t_m * v[sector - 1][0] + t_n * v[sector % 6][0] + t_0 / 2;
    *d_v = t_m * v[sector - 1][1] + t_n * v[sector % 6][1] + t_0 / 2;
    *d_w = t_m * v[sector - 1][2] + t_n * v[sector % 6][2] + t_0 / 2;

}



