#include "pid.hpp"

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

// calc() 移到 pid.hpp，保持初始化接口位于本文件。
