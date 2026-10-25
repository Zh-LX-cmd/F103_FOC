#ifndef FOC_H
#define FOC_H



#ifdef __cplusplus
extern "C" {
#endif

void SVPWM_Calc(float phi, float d, float q, float *d_u, float *d_v, float *d_w);

#ifdef __cplusplus
}
#endif



#endif 
