#include "pid.hpp"

namespace
{
float clamp_symmetric(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}
}

void PID_c::init()
{
    p_term = 0.0f;
    integral = 0.0f;
    d_term = 0.0f;
    output = 0.0f;
    last_error_ = 0.0f;
}

void PID_c::init(const Config &new_config)
{
    config = new_config;
    init();
}

float PID_c::calc(float error, float output_limit)
{
    output_limit = output_limit > 0.0f ? output_limit : 0.0f;
    float integral_limit = config.integral_limit > 0.0f ? config.integral_limit : 0.0f;
    // 同一个位置 PID 在直接模式输出调制量、串级模式输出 RPM，积分也不超过本次输出上限。
    if (integral_limit > output_limit) integral_limit = output_limit;

    p_term = config.Kp * error;
    integral = clamp_symmetric(integral + config.Ki * error, integral_limit);
    d_term = config.Kd * (error - last_error_);
    output = clamp_symmetric(p_term + integral + d_term, output_limit);
    last_error_ = error;
    return output;
}
