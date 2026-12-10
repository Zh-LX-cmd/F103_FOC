#ifndef PID_HPP
#define PID_HPP

#include "user_math.h"

// 位置式 PID；只负责算法，不依赖 HAL。
class PID_c
{
public:
    struct Config
    {
        float Kp = 0.0f;
        float Ki = 0.0f; // 离散积分系数：每次累加 Ki * error，不额外乘 dt
        float Kd = 0.0f; // 离散微分系数：Kd * (error - last_error)，不额外除 dt
        float integral_limit = 0.0f; // 积分输出幅值上限，单位与 PID 输出相同；0 表示不允许积分输出
    };

    Config config; // 调试器直接修改此处的增益及积分限值
    float p_term = 0.0f; // 本次比例输出
    float integral = 0.0f; // 累计积分输出，不是历史总输出
    float d_term = 0.0f; // 本次微分输出
    float output = 0.0f; // 限幅后实际返回的输出

    void init(); // 清空历史，保留 config；无力模式也使用此接口
    void init(const Config &new_config); // 设置配置并清空历史
    inline float calc(float error, float output_limit); // output_limit 为对称输出限值的幅值

private:
    float last_error_ = 0.0f;
};

// 高频调用点可见实现；__attribute__((always_inline))GCC 强制内联，避免跨 cpp 的通用 PID 调用开销。
inline __attribute__((always_inline)) float PID_c::calc(float error, float output_limit)
{
    output_limit = output_limit > 0.0f ? output_limit : 0.0f;
    float integral_limit = config.integral_limit > 0.0f ? config.integral_limit : 0.0f;
    if (integral_limit > output_limit) integral_limit = output_limit;

    p_term = config.Kp * error;
    integral = user_val_limit(integral + config.Ki * error, -integral_limit, integral_limit);
    float sum = p_term + integral;
    if (config.Kd != 0.0f)
    {
        d_term = config.Kd * (error - last_error_);
        sum += d_term;
    }
    else
    {
        d_term = 0.0f;
    }
    output = user_val_limit(sum, -output_limit, output_limit);
    last_error_ = error;
    return output;
}

#endif
