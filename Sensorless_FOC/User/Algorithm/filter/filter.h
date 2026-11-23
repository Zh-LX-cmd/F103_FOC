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
float low_pass_filter(float input, LowPassFilter_t *state);

#ifdef __cplusplus
}
#endif

#endif 
