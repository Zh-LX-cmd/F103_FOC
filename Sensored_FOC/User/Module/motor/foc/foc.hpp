#ifndef FOC_HPP
#define FOC_HPP

#define FOC_PWM_SPWM 0
#define FOC_PWM_SVPWM 1
// 修改此宏后重新编译；默认保持原来的 SVPWM。
#ifndef FOC_PWM_MODE
#define FOC_PWM_MODE FOC_PWM_SPWM
#endif
#if FOC_PWM_MODE != FOC_PWM_SPWM && FOC_PWM_MODE != FOC_PWM_SVPWM
#error "Invalid FOC_PWM_MODE"
#endif











#ifdef __cplusplus
extern "C" {
#endif

// 统一接口：dq 以 Vdc/sqrt(3) 归一化，输出三相占空比。
// SPWM 线性幅值上限 sqrt(3)/2；SVPWM 为 1。
// 两种模式均在超过各自线性幅值上限时同比例缩小 dq 矢量。
void PWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
void PWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);
void SPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
void SPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);

void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
// 已知角度的正余弦时复用计算结果，避免再次查表。
void SVPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);




#ifdef __cplusplus
}
#endif



#endif 


