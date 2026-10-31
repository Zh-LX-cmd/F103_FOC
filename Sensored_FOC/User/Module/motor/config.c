#include "config.h"

// 原版参数初值；当前速度单位和控制周期不同，需重新调参，不代表已验证。
PID_Config_t position_config = {.Kp = 3.5f, .Ki = 0.0f,   .Kd = 7.0f};
PID_Config_t speed_config    = {.Kp = 0.02f, .Ki = 0.001f, .Kd = 0.0f};
PID_Config_t torque_d_config = {.Kp = 1.2f, .Ki = 0.02f,  .Kd = 0.0f};
PID_Config_t torque_q_config = {.Kp = 1.2f, .Ki = 0.02f,  .Kd = 0.0f};
