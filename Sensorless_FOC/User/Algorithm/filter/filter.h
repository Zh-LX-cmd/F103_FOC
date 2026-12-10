#ifndef FILTER_H
#define FILTER_H

#include <stdbool.h>

typedef struct
{
    float last_output; // 上一次滤波输出，单位与输入一致
    float output;      // 本次滤波输出，单位与输入一致
    float alpha;       // 滤波系数 [0, 1]，越小越平滑
    bool initialized;  // 首次调用时直接采用输入值
} LowPassFilter_t;


#ifdef __cplusplus
extern "C" {
#endif

/* 每路独立保存 state；设置 alpha，initialized 初始为 false，返回本次输出。 */
//inline：允许在调用处直接展开计算  让函数被内联
//static	限制函数的链接范围，适合在头文件中定义
static inline float low_pass_filter(float input, LowPassFilter_t *state)
{
    if (!state->initialized)
    {
        state->last_output = input;
        state->output = input;
        state->initialized = true;
    }
    else
    {
        state->last_output = state->output;
        state->output = state->last_output + state->alpha * (input - state->last_output);
    }
    return state->output;
}

#ifdef __cplusplus
}
#endif

#endif 
