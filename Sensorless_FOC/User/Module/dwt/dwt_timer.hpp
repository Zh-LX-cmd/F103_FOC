#ifndef DWT_TIMER_HPP
#define DWT_TIMER_HPP

#include "stm32f1xx.h"

struct DwtTiming_t
{
    uint32_t cycles = 0;     // 最近一次耗时，CPU 周期数
    uint32_t max_cycles = 0; // 历史最长耗时；调试时可写 0 重新统计
    uint32_t elapsed_us = 0; // 整数微秒；ADC 实时更新，子计时每 20 ms 刷新，精确值查看 cycles
    uint32_t max_us = 0;     // 历史最长耗时，微秒刷新频率同 elapsed_us
};

inline volatile DwtTiming_t adc_callback_timing;
inline volatile DwtTiming_t current_calc_timing; // Calc_Current_Park：选角、Park 与电流滤波；不含 Clarke/观测器
inline volatile DwtTiming_t smo_timing;             // SMO 电流模型与反电动势滤波
inline volatile DwtTiming_t pll_timing;             // PLL 鉴相、PI 和角度更新
inline volatile DwtTiming_t control_step_timing;    // 模式处理、控制环与 PWM；包含内部子计时
inline volatile DwtTiming_t svpwm_calc_timing;   // Foc_Step 中 SVPWM_Calc 的耗时
inline bool dwt_timer_initialized = false;

// C++ 作用域计时：函数正常退出或提前 return 都会保存结果。
class DwtTimerScope
{
public:
    explicit DwtTimerScope(volatile DwtTiming_t &result, bool realtime_us = false)
        : result_(result), realtime_us_(realtime_us)
    {
        if (!dwt_timer_initialized)
        {
            CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
            DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
            __ISB();
            dwt_timer_initialized = true;
        }
        start_ = DWT->CYCCNT; // 不清零计数器，避免干扰调试器或其他计时使用者
    }

    ~DwtTimerScope()
    {
        const uint32_t elapsed = DWT->CYCCNT - start_;
        result_.cycles = elapsed;
        if (elapsed > result_.max_cycles) result_.max_cycles = elapsed;
        // 子计时只记录周期数，微秒换算交给主循环，减少高频计时开销。
        if (!realtime_us_) return;
        const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
        result_.elapsed_us = elapsed / cycles_per_us;
        result_.max_us = result_.max_cycles / cycles_per_us;
    }

    DwtTimerScope(const DwtTimerScope &) = delete;
    DwtTimerScope &operator=(const DwtTimerScope &) = delete;

private:
    volatile DwtTiming_t &result_;
    uint32_t start_;
    bool realtime_us_;
};

// 主循环调用：每 20 ms 刷新子计时的微秒观察值，不影响逐次记录最大周期数。
inline void Update_Dwt_Timing_Us(uint32_t now)
{
    static uint32_t last_tick = 0;
    if (now - last_tick < 20U) return;
    last_tick = now;

    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    volatile DwtTiming_t *const timings[] = {
        &current_calc_timing,
        &smo_timing,
        &pll_timing,
        &control_step_timing,
        &svpwm_calc_timing
    };
    //把数组里的元素依次取出来处理
    for (auto timing : timings)
    {
        timing->elapsed_us = timing->cycles / cycles_per_us;
        timing->max_us = timing->max_cycles / cycles_per_us;
    }
}

#endif
