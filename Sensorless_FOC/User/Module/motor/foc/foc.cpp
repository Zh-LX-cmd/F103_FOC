#include <math.h>
#include "foc.hpp"
#include "arm_math.h"
#include "user_math.h"
#include "config.h"






/**
 * @brief 获取 FOC 电压调制类的唯一实例
 * @return FOC 电压调制类指针
 * @note 单例在cpp里写会在此处创建，如果写在类里会在第一调用的地方出现，如果第一次调用时在中断或者回调里会出现问题，导致程序卡死
 */
Foc_c* Foc_c::GetInstance()     //单例模式，返回类的唯一实例
{
    static Foc_c instance;
    return &instance;
}
/* 函数定义    ---------------------------------------------------------------------------------------------------------*/
/***********************************************************************************************************************
 * @brief FOC 电压调制类构造函数
 *
 * @note 无
 **********************************************************************************************************************/
Foc_c::Foc_c()
{
    pll_pid.init({SMO_PLL_KP, SMO_PLL_KI * MOTOR_ADC_DT, 0.0f, SMO_PLL_OMEGA_MAX});
}

/***********************************************************************************************************************
* @brief FOC 电压调制类析构函数
*
* @note 写着玩的
**********************************************************************************************************************/

Foc_c::~Foc_c()
{

}



/**
 * @brief 每1ms更新交接就绪判断；不修改观测器和PLL的控制状态。
 * @param openloop_speed_e 开环指令电角速度，rad/s；内部换算为机械RPM判断。
 */
bool Foc_c::SMO_Is_Ready(float openloop_speed_e)
{
    const float openloop_rpm = openloop_speed_e * (rad2rpm / POLE_PAIRS);
    const float estimated_rpm = low_pass_filter(pll_hat_speed_e * (rad2rpm / POLE_PAIRS), &smo_ready_speed_filter);
    const float phase_error = low_pass_filter(fabsf(pll_theta_err), &smo_ready_error_filter);
    const float speed_error_rpm = estimated_rpm - openloop_rpm;
    // 速度门槛、同方向、速度接近和鉴相误差小，必须同时满足。
    // 门槛与开环上限相同时直接比较电角速度，避免往返换算RPM的舍入误差阻止交接。
    const bool speed_ready = fabsf(openloop_speed_e) >= SMO_CHECK_READY_SPEED_E;
    const bool direction_ready = openloop_rpm * estimated_rpm > 0.0f;
    const bool speed_error_ready = fabsf(speed_error_rpm) <= SMO_READY_SPEED_ERROR_RPM;
    const bool phase_error_ready = phase_error <= SMO_READY_PLL_ERROR;
    const bool ready = speed_ready && direction_ready && speed_error_ready && phase_error_ready;

    // 判断完成后统一保存，避免短路判断使某些观察项没有更新。
    smo_ready_check = {openloop_rpm, estimated_rpm, speed_error_rpm, phase_error,
                       speed_ready, direction_ready, speed_error_ready, phase_error_ready, ready};
    return ready;
}

/**
 * @brief 对 SMO 的 dq 反电动势滤波，按原工程阈值判断是否疑似失锁。
 * @return true 表示 |Ed| > 0.4 V 或 |Eq| 低于切换反电动势参考幅值的 70%。
 * @note 输入为 smo_hat_e_dq，结果保存至 smo_check_e_dq，单位均为 V。
 *       d/q 各自使用独立滤波状态，系数为 0.005，首次调用直接采用输入。
 *       应在无感闭环建立后按固定周期调用；滤波响应时间随调用周期变化。
 *       本函数只返回检测结果，不切换模式或停止 PWM。
 */
bool Foc_c::SMO_Check_Lose(bool record_fault)
{
    smo_check_e_dq.d = low_pass_filter(smo_hat_e_dq.d, &smo_check_d_filter);
    smo_check_e_dq.q = low_pass_filter(smo_hat_e_dq.q, &smo_check_q_filter);

    const unsigned int reason = (fabsf(smo_check_e_dq.d) > 0.4f ? 1U : 0U)
        | (fabsf(smo_check_e_dq.q) < SMO_CHECK_READY_SPEED_E * PSI_F * 0.7f ? 2U : 0U);
    if (reason != 0U && record_fault)
    {
        smo_lose_reason = reason;
        smo_lose_e_dq = smo_check_e_dq;
        smo_lose_speed_e = pll_hat_speed_e;
    }
    return reason != 0U;
}



/**
 * @brief 限制 dq 坐标系电压幅值，避免占空比超过约 0.9。
 * @param d d 轴归一化电压指针，无量纲；基准 Vdc/sqrt(3)。
 * @param q q 轴归一化电压指针，与 d 同基准。
 * @param mode PWM 模式，FOC_PWM_SPWM 或 FOC_PWM_SVPWM。
 * @return 返回缩放比例，1 表示未缩放，<1 表示已缩放。
 */
float Foc_c::PWM_Limit_Voltage(float *d, float *q, int mode)
{
    pwm_mode = mode;
    voltage_limit = mode == FOC_PWM_SPWM ? 0.69f : 0.8f;
    requested_d = *d;
    requested_q = *q;
    scale = 1.0f;           //0.5+0.69/sqrt(3)≈0.9，0.5+0.8/2=0.9
    // 正常电压范围内直接比较平方，仅超限时开平方并更新幅值。
    magnitude_squared = *d * *d + *q * *q;
    if (magnitude_squared > voltage_limit * voltage_limit)
    {
        magnitude = sqrtf(magnitude_squared);
        scale = voltage_limit / magnitude;
        *d *= scale;
        *q *= scale;
    }
    voltage_d = *d;
    voltage_q = *q;
    return scale;
}


/**
 * @brief 通过逆 Park 变换和相邻电压矢量作用时间计算三相 SVPWM 占空比。
 * @param phi dq 坐标系相对 alpha-beta 坐标系的电角度，单位 rad。
 * @param d d 轴电压，以 Vdc/sqrt(3) 为基准归一化。
 * @param q q 轴电压，与 d 使用相同基准。
 * @param d_u 输出 U 相上桥臂占空比的指针。
 * @param d_v 输出 V 相上桥臂占空比的指针。
 * @param d_w 输出 W 相上桥臂占空比的指针。
 * @note 输入须为有限值，输出指针须有效。幅值 1 对应基波相电压峰值 Vdc/sqrt(3)。
 *       逆 Park 前将矢量幅值限制到 0.8，使对称零矢量分配的占空比不超过约 0.9。
 */
void Foc_c::SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    SVPWM_Calc_SinCos(arm_sin_f32(phi), arm_cos_f32(phi), d, q, d_u, d_v, d_w);
}

/**
 * @brief 已知电角度正余弦时计算 SVPWM，复用 Park 变换结果，避免重复查表。
 * @param sin_phi 电角度的正弦值。
 * @param cos_phi 同一电角度的余弦值，应满足 sin_phi^2+cos_phi^2 约为 1。
 * @note d、q 及三相输出指针的含义、输入范围与 SVPWM_Calc 相同。
 */
void Foc_c::SVPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    PWM_Limit_Voltage(&d, &q, FOC_PWM_SVPWM);
    // 六个非零电压矢量对应的上桥臂开关状态，1 表示上管导通。
    static const int switch_states[6][3] = {{1, 0, 0},   
                         {1, 1, 0}, 
                         {0, 1, 0}, 
                         {0, 1, 1}, 
                         {0, 0, 1}, 
                         {1, 0, 1}};   
    // K = 4A + 2B + C  查找表
    static const int K_to_sector[] = {4, 6, 5, 5, 3, 1, 2, 2};  
    // 反 Park 变换：将 dq 调制指令转换到静止 αβ 坐标系，phi 单位 rad
    /*
        alpha = d * cos_phi - q * sin_phi;
        beta  = d * sin_phi + q * cos_phi;
    */
    float alpha_local, beta_local;
    arm_inv_park_f32(d, q, &alpha_local, &beta_local, sin_phi, cos_phi);

    const bool A = beta_local > 0.0f;
    const bool B = fabsf(beta_local) > SQRT3 * fabsf(alpha_local);
    const bool C = alpha_local > 0.0f;

    const int K = 4 * A + 2 * B + C;
    const int sector_local = K_to_sector[K];

    // 下标 0～6 对应 0°～360°，替代每周期四次固定扇区角的三角函数计算。
    static const float sin_sector[7] = {0.0f, 0.8660254037844386f, 0.8660254037844386f,
                                      0.0f, -0.8660254037844386f, -0.8660254037844386f, 0.0f};
    static const float cos_sector[7] = {1.0f, 0.5f, -0.5f, -1.0f, -0.5f, 0.5f, 1.0f};
    // t_m、t_n：所在扇区两个相邻非零矢量的作用时间 / PWM 周期。
    const float tm = sin_sector[sector_local] * alpha_local - cos_sector[sector_local] * beta_local;
    const float tn = beta_local * cos_sector[sector_local - 1] - alpha_local * sin_sector[sector_local - 1];
    const float t0 = 1.0f - tm - tn;
    const float half_t0 = t0 * 0.5f; // 本次调用算一次，三相共用；下次调用会重新计算

    // 将零矢量时间均分给 000、111，得到各上桥臂导通时间比例。
    const int next_sector = sector_local % 6;
    const float du = (switch_states[sector_local - 1][0] ? tm : 0.0f)
                   + (switch_states[next_sector][0] ? tn : 0.0f) + half_t0;
    const float dv = (switch_states[sector_local - 1][1] ? tm : 0.0f)
                   + (switch_states[next_sector][1] ? tn : 0.0f) + half_t0;
    const float dw = (switch_states[sector_local - 1][2] ? tm : 0.0f)
                   + (switch_states[next_sector][2] ? tn : 0.0f) + half_t0;

    // 计算完成后统一保存观察成员，避免输出指针写入干扰中间量复用。
    sin_value = sin_phi;
    cos_value = cos_phi;
    alpha = alpha_local;
    beta = beta_local;
    sector = sector_local;
    t_m = tm;
    t_n = tn;
    t_0 = t0;
    u = v = w = 0.0f;
    duty_u = du;
    duty_v = dv;
    duty_w = dw;
    *d_u = du;
    *d_v = dv;
    *d_w = dw;

}



/**
 * @brief SPWM，参数顺序、指针输出与 SVPWM_Calc 一致。
 * @param phi 电角度，单位 rad。
 * @param d d 轴电压，以 Vdc/sqrt(3) 为基准归一化。
 * @param q q 轴电压，与 d 使用相同基准。
 * @note 输入须为有限值，输出指针须有效；矢量幅值超过 0.69 时同比例缩小。
 *       三相上桥臂占空比约为 [0.102,0.898]。
 */
void Foc_c::SPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
    SPWM_Calc_SinCos(arm_sin_f32(phi), arm_cos_f32(phi), d, q, d_u, d_v, d_w);
}

// sin_phi、cos_phi 来自同一电角度，可复用 Park 变换结果。
void Foc_c::SPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q,
                     float *d_u, float *d_v, float *d_w)
{
    PWM_Limit_Voltage(&d, &q, FOC_PWM_SPWM);
    sin_value = sin_phi;
    cos_value = cos_phi;
    sector = 0;
    t_m = t_n = t_0 = 0.0f;
    arm_inv_park_f32(d, q, &alpha, &beta, sin_phi, cos_phi);
    // 等幅值 Clarke 逆变换，三相电压以 Vdc/sqrt(3) 归一化。
    u = alpha;
    v = (SQRT3 * beta - alpha) * 0.5f;
    w = -(SQRT3 * beta + alpha) * 0.5f;
    // 电压除以 Vdc 后加 50% 偏置，限幅消除浮点舍入越界。
    *d_u = duty_u = user_val_limit(0.5f + u * INV_SQRT3, 0.0f, 1.0f);
    *d_v = duty_v = user_val_limit(0.5f + v * INV_SQRT3, 0.0f, 1.0f);
    *d_w = duty_w = user_val_limit(0.5f + w * INV_SQRT3, 0.0f, 1.0f);
}

void Foc_c::PWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w)
{
#if FOC_PWM_MODE == FOC_PWM_SPWM
    SPWM_Calc(phi, d, q, d_u, d_v, d_w);
#else
    SVPWM_Calc(phi, d, q, d_u, d_v, d_w);
#endif
}

void Foc_c::PWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q,
                    float *d_u, float *d_v, float *d_w)
{
#if FOC_PWM_MODE == FOC_PWM_SPWM
    SPWM_Calc_SinCos(sin_phi, cos_phi, d, q, d_u, d_v, d_w);
#else
    SVPWM_Calc_SinCos(sin_phi, cos_phi, d, q, d_u, d_v, d_w);
#endif
}






/* ---------------------------------------------------滑膜观测器相关函数------------------------------------------------------*/


void Foc_c::Smo_Var_Init()
{
    smo_ready_check = {};
    smo_ready_speed_filter = {0.0f, 0.0f, SMO_READY_FILTER_ALPHA, false};
    smo_ready_error_filter = {0.0f, 0.0f, SMO_READY_FILTER_ALPHA, false};
    smo_lose_reason = 0U;
    smo_lose_e_dq = {0.0f, 0.0f};
    smo_lose_speed_e = 0.0f;
    smo_i_decay = expf(-(MOTOR_RS * MOTOR_ADC_DT) / MOTOR_LS);
    smo_i_drive_gain = (1.0f - smo_i_decay) / MOTOR_RS;
    smo_hat_i_ab = {0.0f, 0.0f};
    smo_tilde_i_ab = {0.0f, 0.0f};
    smo_z_ab = {0.0f, 0.0f};
    smo_hat_e_dq = {0.0f, 0.0f};
    smo_e_alpha_filter = {0.0f, 0.0f, smo_e_alpha_filter.alpha, false};
    smo_e_beta_filter = {0.0f, 0.0f, smo_e_beta_filter.alpha, false};
    smo_hat_e_ab = {0.0f, 0.0f};
    smo_check_e_dq = {0.0f, 0.0f};
    smo_check_d_filter = {0.0f, 0.0f, smo_check_d_filter.alpha, false};
    smo_check_q_filter = {0.0f, 0.0f, smo_check_q_filter.alpha, false};
    pll_pid.init(); // 保留已配置的增益，复位 PI 历史
    pll_hat_theta_e = 0.0f;
    pll_hat_speed_e = 0.0f;
    pll_theta_err = 0.0f;
}


/**
 *  @brief 滑膜观测器，估计电机反电动势。
 */
void Foc_c::Smo(AbAxis motor_i_ab , AbAxis motor_u_ab)
{
    // 算实际电流与估计电流的误差
    smo_tilde_i_ab.alpha = motor_i_ab.alpha - smo_hat_i_ab.alpha;
    smo_tilde_i_ab.beta = motor_i_ab.beta - smo_hat_i_ab.beta;

    // 根据误差生成校正电压 z   展开的sat函数，减少计算量
    if (smo_tilde_i_ab.alpha > SMO_SAT_A )
        smo_z_ab.alpha = -SMO_K;
    else if (smo_tilde_i_ab.alpha < -SMO_SAT_A )
        smo_z_ab.alpha = SMO_K;
    else
        smo_z_ab.alpha = -(SMO_K / SMO_SAT_A ) * smo_tilde_i_ab.alpha;

    if (smo_tilde_i_ab.beta > SMO_SAT_A )
        smo_z_ab.beta = -SMO_K;
    else if (smo_tilde_i_ab.beta < -SMO_SAT_A )
        smo_z_ab.beta = SMO_K;
    else
        smo_z_ab.beta = -(SMO_K / SMO_SAT_A ) * smo_tilde_i_ab.beta;

    // 可以直接用sat函数，但是上述展开后能减少计算量
    // smo_z_ab.alpha = -SMO_K * sat(smo_tilde_i_ab.alpha / SMO_SAT_A );
    // smo_z_ab.beta = -SMO_K * sat(smo_tilde_i_ab.beta / SMO_SAT_A );

    // 更新下一时刻的估计电流
    smo_hat_i_ab.alpha = smo_i_decay * smo_hat_i_ab.alpha + smo_i_drive_gain * (motor_u_ab.alpha - smo_z_ab.alpha);
    smo_hat_i_ab.beta = smo_i_decay * smo_hat_i_ab.beta + smo_i_drive_gain * (motor_u_ab.beta - smo_z_ab.beta);

    // 对应步骤将$z_\alpha$输入低通滤波得到并更新$\hat{e_\alpha}$
    smo_hat_e_ab.alpha = low_pass_filter(smo_z_ab.alpha, &smo_e_alpha_filter);
    smo_hat_e_ab.beta = low_pass_filter(smo_z_ab.beta, &smo_e_beta_filter);
}


/* ---------------------------------------------------滑膜观测器相关函数------------------------------------------------------*/

/* ---------------------------------------------------PLL锁相环函数------------------------------------------------------*/

/**
 * @brief 用 SMO 反电动势进行 PLL 锁相，更新估计电角速度与电角度。
 * @note 无显式参数；输入为 smo_hat_e_ab，单位 V，由 Smo() 更新。
 *       pll_hat_speed_e 单位 rad/s，pll_hat_theta_e 单位 rad，范围 [0, 2π)。
 *       按 MOTOR_ADC_DT 周期调用；应在反电动势足够时使用，非零速定位算法。
 *       下标 est 表示估计值，Ts 为控制周期，ε 为分母正则项，I 为 PI 积分状态。
 *       鉴相误差无量纲；估计速度接近实际速度时，小角度误差下有：
 *       err = −ed_est / (ωe_est × ψf + ε) ≈ sin(θe − θe_est) ≈ θe − θe_est
 *       本工程 PID 的 Ki 为离散系数，配置值 Ki_discrete = SMO_PLL_KI × Ts。
 *       先用旧积分 I[k] 加本拍比例项推进角度，再累加积分。
 *       pll_pid.output 保存推进角度的变化率，pll_hat_speed_e 输出更新后的积分速度。
 *       开环交接时沿用通过就绪检查的 PLL 角度、速度和积分状态。
 */
void Foc_c::PLL()
{
    int hat_theta_hex = rad_to_index(pll_hat_theta_e);
    float sin_theta = sin_table(hat_theta_hex);
    float cos_theta = cos_table(hat_theta_hex);
    PLL_SinCos(sin_theta, cos_theta);
}

// 与 PLL() 相同的鉴相和更新过程，调用方保证正余弦来自当前 pll_hat_theta_e。
void Foc_c::PLL_SinCos(float sin_theta, float cos_theta)
{
    arm_park_f32(smo_hat_e_ab.alpha,
                 smo_hat_e_ab.beta,
                 &smo_hat_e_dq.d,
                 &smo_hat_e_dq.q,
                 sin_theta,
                 cos_theta);

    // 鉴相分母继续使用上一拍推进角度的变化率，与原鉴相结构一致。
    pll_theta_err = -smo_hat_e_dq.d / (pll_pid.output * PSI_F + 1e-6f);

    pll_pid.p_term = pll_pid.config.Kp * pll_theta_err;
    pll_pid.output = user_val_limit(pll_pid.integral + pll_pid.p_term, -SMO_PLL_OMEGA_MAX, SMO_PLL_OMEGA_MAX);
    pll_hat_theta_e = loop_fp32_constrain(pll_hat_theta_e + pll_pid.output * MOTOR_ADC_DT, 0.0f, 2.0f * PI);
    if (pll_hat_theta_e >= 2.0f * PI)
        pll_hat_theta_e = 0.0f; // 现有循环限幅保留上端点，这里严格统一为 [0,2π)。

    // Ki 已乘控制周期，积分速度供外部使用。
    const float integral_limit = user_val_limit(pll_pid.config.integral_limit, 0.0f, SMO_PLL_OMEGA_MAX);
    pll_pid.integral = user_val_limit(pll_pid.integral + pll_pid.config.Ki * pll_theta_err, -integral_limit, integral_limit);
    pll_hat_speed_e = pll_pid.integral;
}

/* ---------------------------------------------------PLL锁相环函数------------------------------------------------------*/




