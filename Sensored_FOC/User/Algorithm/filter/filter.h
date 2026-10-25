#ifndef FILTER_H
#define FILTER_H



#ifdef __cplusplus
extern "C" {
#endif

/* alpha 范围为 [0, 1]；传入本次输入和上次输出，返回本次滤波输出。 */
float low_pass_filter(float input, float last_output, float alpha);

#ifdef __cplusplus
}
#endif

#endif 
