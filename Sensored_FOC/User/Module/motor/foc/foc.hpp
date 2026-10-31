#ifndef FOC_HPP
#define FOC_HPP











#ifdef __cplusplus
extern "C" {
#endif

void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);




#ifdef __cplusplus
}
#endif



#endif 
