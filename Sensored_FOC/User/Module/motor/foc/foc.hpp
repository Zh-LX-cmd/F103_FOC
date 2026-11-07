#ifndef FOC_HPP
#define FOC_HPP











#ifdef __cplusplus
extern "C" {
#endif

void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);
// 已知角度的正余弦时复用计算结果，避免再次查表。
void SVPWM_Calc_SinCos(float sin_phi, float cos_phi, float d, float q, float *d_u, float *d_v, float *d_w);




#ifdef __cplusplus
}
#endif



#endif 
