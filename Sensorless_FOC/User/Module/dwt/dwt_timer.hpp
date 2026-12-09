#ifndef DWT_TIMER_HPP
#define DWT_TIMER_HPP

#include "stm32f1xx.h"

struct DwtTiming_t
{
    uint32_t cycles = 0;     // 最近一次耗时，CPU 周期数
    uint32_t max_cycles = 0; // 历史最长耗时；调试时可写 0 重新统计
    uint32_t elapsed_us = 0; // 最近一次耗时，整数微秒；小数部分截去，精确值查看 cycles
    uint32_t max_us = 0;     // 历史最长耗时，整数微秒
};

inline volatile DwtTiming_t adc_callback_timing;
inline volatile DwtTiming_t current_calc_timing; // CalcCurrent：Clarke/Park 变换与电流滤波
inline volatile DwtTiming_t voltage_rebuild_timing; // 上周期占空比重建 alpha-beta 电压
inline volatile DwtTiming_t smo_timing;             // SMO 电流模型与反电动势滤波
inline volatile DwtTiming_t pll_timing;             // PLL 鉴相、PI 和角度更新
inline volatile DwtTiming_t control_step_timing;    // 模式处理、控制环与 PWM；包含内部子计时
inline volatile DwtTiming_t open_loop_vf_timing;    // Open_Loop_VF_Control：SVPWM、PWM 更新及角度递增
inline volatile DwtTiming_t open_loop_If_timing;    // Open_Loop_IF_Control：SVPWM、PWM 更新及角度递增
inline volatile DwtTiming_t svpwm_calc_timing;   // Foc_Step 中 SVPWM_Calc 的耗时
inline volatile DwtTiming_t pwm_update_timing;   // Foc_Step 中 Set_PWM_Duty 的耗时
inline volatile DwtTiming_t spi_callback_timing; // SPI 收发完成回调主体，不含回调外的 HAL DMA 处理
inline bool dwt_timer_initialized = false;

// C++ 作用域计时：函数正常退出或提前 return 都会保存结果。
class DwtTimerScope
{
public:
    explicit DwtTimerScope(volatile DwtTiming_t &result) : result_(result)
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
        // Cortex-M3 支持整数除法；避免每个高频中断都执行软件浮点换算，改变被测负载。
        const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
        result_.elapsed_us = elapsed / cycles_per_us;
        result_.max_us = result_.max_cycles / cycles_per_us;
    }

    DwtTimerScope(const DwtTimerScope &) = delete;
    DwtTimerScope &operator=(const DwtTimerScope &) = delete;

private:
    volatile DwtTiming_t &result_;
    uint32_t start_;
};

#endif
