#ifndef PID_HPP
#define PID_HPP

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
    float calc(float error, float output_limit); // output_limit 为对称输出限值的幅值

private:
    float last_error_ = 0.0f;
};

#endif
