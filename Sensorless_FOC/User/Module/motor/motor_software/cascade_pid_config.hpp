#ifndef CASCADE_PID_CONFIG_HPP
#define CASCADE_PID_CONFIG_HPP

#include "pid.hpp"

// 仅供位置-速度-力矩模式初始化，顺序：Kp、Ki、Kd、integral_limit。
// 独立调参起点，尚未完成实机整定；Ki/Kd 按每次 4 kHz 调用定义。
namespace Cascade_PID_Config
{
constexpr PID_c::Config position = {200.0f, 0.0f, 20.0f, 0.0f}; // rad -> RPM
constexpr PID_c::Config speed = {0.001f, 0.00005f, 0.0f, 0.6f}; // RPM -> 归一化 q 轴电流
constexpr PID_c::Config torque_d = {1.2f, 0.01f, 0.0f, 0.5f}; // 归一化 d 轴电流 -> 调制量
constexpr PID_c::Config torque_q = {1.2f, 0.01f, 0.0f, 0.5f}; // 归一化 q 轴电流 -> 调制量
}

#endif
