# 无感 FOC 开发与调试记录

2026 年 12 月 9 日—17 日 · STM32F103 · SMO + PLL · VF 启动，速度电流双闭环

记录从 ADC 中断超时到无感稳定运行的实际调试过程。以下波形来自当时 Ozone 的原始截图，参数以各阶段实验记录及最终工程配置为准。

## 1. ADC 中断超时与计算耗时优化

### 1.1 发现问题

加入滑模观测器与 PLL 后，ADC 中断内同时执行电流采样、坐标变换、观测器、锁相环、PID 和 SVPWM。原定控制频率为 4 kHz，每次控制只有 250 μs 的时间预算（72 MHz 对应 18000 个 CPU 周期）。

通过 DWT 分段统计耗时，发现 ADC 中断曾达到约 276 μs，超过控制周期。此时观测器仍使用固定的 250 μs 作为积分步长，实际更新间隔却可能变长或漏掉控制周期，导致电流模型、PLL 角度积分与实际电机运动失配。

![初期 ADC 耗时约 276 μs](docs/images/sensorless/timing-before.png)

### 1.2 优化过程

| 优化位置 | 具体做法 | 减少的开销 |
|---|---|---|
| 停机处理 | 只在进入停止状态时清 PID 和相关状态 | 避免每拍重复初始化 |
| PWM 电压限幅 | 先比较 $d^2+q^2$ 与限幅平方，超限才开方 | 省去正常工作时的开方及除法 |
| 固定系数 | 电机参数、控制周期、单位转换等常量提前计算，除以常量改用乘倒数 | 减少运行时浮点运算 |
| 数学函数 | 对短小的限幅、回绕、滤波、PID 等热路径函数内联 | 减少高频函数调用开销 |
| 速度环 | 从随电流环更新调整为 1 kHz | 每 4 拍电流控制才进行一次速度 PI 运算 |
| SVPWM | 固定扇区三角函数查表，复用 Park 正余弦，零矢量时间的一半只计算一次 | 减少三角函数、重复变换和算术运算 |
| 转子数据 | 按需计算，统一使用回绕后的 rotor_angle_elec，去除重复电角度变量 | 减少重复处理 |
| MT6701 | CRC 改用查表法，按需更新数据 | 减少编码器处理时间 |

例如 SVPWM 中每次的 t_0 都不同，但同一次计算中多个相的占空比会使用相同的 t_0/2，因此可以先计算 half_t0，供本拍各相复用。实际节省程度与编译器优化有关。

![优化中间阶段，约 254 μs](docs/images/sensorless/timing-mid.png)

![继续优化后约 241 μs](docs/images/sensorless/timing-after.png)

12 月 10 日的版本中大部分 ADC 耗时约 220 μs，仍存在超时情况。继续优化 SVPWM 和编码器处理后，12 月 12 日有感运行并开启后台观测器时，记录到的最大耗时约 230 μs，剩余约 20 μs 的周期余量。该值是当时的实测结果。

### 1.3 优化后的实际效果

控制频率恢复正常后，在有感控制、后台 SMO + PLL 的测试中，角度误差由此前的大幅回绕变成稳定的小误差，截图中约为 -0.127 rad。这验证了控制周期的稳定性对观测器十分重要。

![ADC 频率恢复后的电角度误差](docs/images/sensorless/timing-angle.png)

相关版本记录为 fcac1a5、a63a7f0、d44e496、bf689f8。最终 PWM 20 kHz、电流控制及观测器 4 kHz、速度环 1 kHz。

## 2. SMO 低速观测能力与参数排查

在有感模式下保持角度和速度反馈来自编码器，同时后台运行 SMO + PLL，观察不同转速时的捕获能力。

- 600 RPM 启动时，PLL 曾达到正、负速度限幅，角度不断回绕。
- 900 RPM 以上通常能够捕获，已经锁定后缓慢降速到 550 RPM 有时仍能跟踪。
- 同一个转速下，初始捕获和从高转速降下来的跟踪结果存在差异。500 RPM 以下的实验难以保持锁定。

![600 RPM 时估计电角速度顶到限幅，1400 rad/s 约等于 1910 RPM](docs/images/sensorless/capture-600.png)

![600 RPM 时角度误差持续回绕](docs/images/sensorless/capture-600-angle.png)

![从高转速降到 550 RPM 后仍能跟踪的角度波形](docs/images/sensorless/tracking-550.png)

曾考虑调整滑模增益 SMO_K 及 sat 线性区 SMO_SAT_A。线性区过窄容易增强开关抖振，过宽可能减弱校正能力。低速反电动势较小也会降低有效观测能力。这一阶段主要确认了现象，尚未通过单独调整滑模参数验证捕获范围的改善，因此继续检查 PLL 和交接过程。

## 3. PLL 结构修改及参数整定

### 3.1 发现原来的 PLL 与 VESC 存在差异

阅读 VESC 的 PLL 实现后，发现其使用旧速度积分和本拍比例校正推进角度，再更新速度积分。原工程的写法直接将 PI 输出作为估计速度，并使用本次更新后的 PI 输出推进角度。

![阅读到的 VESC PLL 实现](docs/images/sensorless/vesc-pll.png)

![当时工程中的 PLL 实现](docs/images/sensorless/pll-original.png)

设鉴相误差为 $\varepsilon$，速度积分为 $I$，控制周期为 $T_s$。忽略限幅时，原来的离散流程为

$$
\begin{aligned}
I_{k+1} &= I_k + K_i T_s\varepsilon_k\\
\hat\omega_k &= K_p\varepsilon_k+I_{k+1}\\
\hat\theta_{k+1} &= \hat\theta_k+T_s\hat\omega_k
\end{aligned}
$$

VESC 风格结构为

$$
\begin{aligned}
\hat\theta_{k+1} &= \hat\theta_k+T_s(I_k+K_p\varepsilon_k)\\
I_{k+1} &= I_k+K_i T_s\varepsilon_k\\
\hat\omega_{k+1} &= I_{k+1}
\end{aligned}
$$

比例项用于快速修正相位，积分项累积频率误差并形成速度估计。将比例校正直接输出给速度环，会使鉴相误差中的高频波动进入速度反馈。

### 3.2 用 Ozone 验证积分项是否能够直接作为速度

在有感模式下，将 PLL 的总输出、比例项和积分项全部换算为机械 RPM 后，与编码器速度同时采集。

![积分项比编码器瞬时速度更加平滑](docs/images/sensorless/pll-integral.png)

![PLL 总输出、比例项、积分项同时比较](docs/images/sensorless/pll-pi.png)

同一光标处的数据如下。

| 量 | 换算为机械 RPM |
|---|---:|
| 目标速度 | 950 |
| 编码器速度 | 951.61 |
| PLL 积分项 | 947.76 |
| PLL 比例项 | 51.83 |
| 原 PLL 速度输出 | 999.58 |

原速度输出约等于 947.76 + 51.83 = 999.59 RPM。稳态下积分项在 950 RPM 附近，原 PI 总输出波动约为 760～1120 RPM。实验说明比例项是原速度估计大幅抖动的重要来源。

随后测试 600→950 RPM 的阶跃，积分速度能够跟随实际速度并在超调后收敛。

![600→950 RPM 时积分速度与编码器速度的动态对照](docs/images/sensorless/pll-step-up.png)

降速时则看到积分项也存在捕获与跟踪限制。950→600 RPM 的阶跃中积分速度滞留在约 960 RPM，950→700 RPM 则能够重新收敛到约 700 RPM。

![950→600 RPM 时估计速度未能跟上](docs/images/sensorless/pll-step-down-600.png)

![950→700 RPM 时最终重新收敛](docs/images/sensorless/pll-step-down-700.png)

因此将 PLL 改为先更新角度，再更新速度积分，外部使用积分值作为估计速度。保留本工程 SMO 反电动势鉴相方式，未更换为 VESC 的观测器。

~~~cpp
pll_theta_err = -smo_hat_e_dq.d / (pll_pid.output * PSI_F + 1e-6f);
pll_pid.p_term = pll_pid.config.Kp * pll_theta_err;
pll_pid.output = user_val_limit(pll_pid.integral + pll_pid.p_term,
                                -SMO_PLL_OMEGA_MAX, SMO_PLL_OMEGA_MAX);

pll_hat_theta_e = loop_fp32_constrain(
    pll_hat_theta_e + pll_pid.output * MOTOR_ADC_DT, 0.0f, 2.0f * PI);

pll_pid.integral = user_val_limit(
    pll_pid.integral + pll_pid.config.Ki * pll_theta_err,
    -integral_limit, integral_limit);
pll_hat_speed_e = pll_pid.integral;
~~~

实际代码还处理了角度的 $2\pi$ 端点以及积分上限。比例与积分的和仍用于角度推进及下一拍的鉴相分母。

### 3.3 认识阻尼比与自然频率

在鉴相器理想归一化、局部锁定、忽略离散延迟与限幅的条件下，二阶 PLL 的特征多项式为

$$
s^2+K_p s+K_i=0
$$

与标准二阶系统比较得到

$$
\omega_n=\sqrt{K_i},\qquad
\zeta=\frac{K_p}{2\sqrt{K_i}},\qquad
f_n=\frac{\omega_n}{2\pi}
$$

其中 $\omega_n$ 是自然角频率，$\zeta$ 为阻尼比。自然频率越高，理想模型的响应越快，同时更容易将观测噪声引入相位修正。保持阻尼比时，将自然频率提高 $a$ 倍，需要将 $K_p$ 提高 $a$ 倍、$K_i$ 提高 $a^2$ 倍。

工程中配置的 SMO_PLL_KI 为连续积分增益，实际离散积分系数是 $K_i T_s$，$T_s=0.00025$ s。

| 阶段 | $K_p$ | 连续 $K_i$ | $\zeta$ | $f_n$ (Hz) | 调整依据 |
|---|---:|---:|---:|---:|---|
| 原始参数 | 128 | 30000 | 0.370 | 27.57 | 原有参数阻尼偏小，先从阻尼比入手 |
| 第一次调整 | 128 | 8194 | 0.707 | 14.41 | 保持 Kp，降低 Ki，将阻尼比调整到约 0.707，观测积分速度 |
| 提升自然频率 | 192 | 18437.57 | 0.707 | 21.61 | 自然频率提高 1.5 倍，改善实际掉速时的跟踪能力 |
| 最终参数 | 230.4 | 26550 | 0.707 | 25.93 | 在上一组基础上提高约 20%，进一步改善加减速跟踪 |

这些是线性化模型的理论参数，实际动态响应还受 SMO、鉴相归一化、控制环和电机参数影响。

第一次降低 Ki 后积分速度已经很平滑，但原总输出仍有明显比例项抖动，见上面的 P/I 对比实验。进一步修改 PLL 结构后，速度反馈平滑了很多，但完全无感时仍可能在交接后失锁，说明还需要排查闭环交接和速度环本身。

![实际采用的 Kp=192、Ki=18437.57](docs/images/sensorless/pll-new-gains.png)

![提高 PLL 自然频率后已能维持无感闭环，但实际速度仍周期性振荡](docs/images/sensorless/pll-new-oscillation.png)

后续配合第 5 节速度 PI 整定以及第 7 节速度斜坡规划，最终能够稳定运行，并完成较大范围的变速。

详细推导请看 [VES的PLL和我一开始写的PLL连续时间分析（数学排版版）](<../VES的PLL和我一开始写的PLL连续时间分析（数学排版版）.md>)。

## 4. 开环切闭环条件的修改

### 4.1 发现仅凭开环速度无法保证 PLL 已收敛

早期将开环爬升到约 600～650 RPM 便准备切换，但实际开环速度与编码器速度都接近 650 RPM 时，PLL 的估计速度可能仍为 -1859 RPM。此时直接交接容易失步。

![开环和编码器速度正确，PLL 估计速度却接近负限幅](docs/images/sensorless/ready-negative-speed.png)

提高开环速度后，PLL 能够在交接前出现短时间的收敛，但切换闭环仍可能立即掉速。

![交接前误差收敛，切换之后电角度失步](docs/images/sensorless/ready-switch-error.png)

![交接后实际转速快速下降](docs/images/sensorless/ready-switch-speed.png)

最初切换时还曾把开环角度、速度、电动势参考直接写入 PLL 积分及观测器状态。已经通过就绪检测的估计状态被覆盖，会人为引入相位或模型状态扰动，随后取消了这部分强制赋值。保留实际 PLL 状态，并在首拍用 PLL 速度初始化速度反馈。

### 4.2 最终就绪条件

开环最高速度、交接门槛和闭环初始目标统一为 950 RPM，使用同一宏定义。就绪判断每 1 ms 执行，以下四项同时连续满足 100 ms 才允许切换。

| 判断项 | 最终条件 |
|---|---|
| 开环速度 | 达到 950 RPM |
| 旋转方向 | 估计速度与开环速度同方向 |
| 速度误差 | 滤波后的估计速度与开环速度的绝对差 ≤ 80 RPM |
| PLL 鉴相误差 | 滤波后的绝对值 ≤ 0.50 |

就绪检测专用滤波系数为 0.05。任何一项不满足则重新累计 100 ms。通过 smo_ready_check 结构体记录开环 RPM、估计 RPM、速度误差、鉴相误差与各条件结果，便于在 Ozone 中确认具体哪个条件未达到。反电动势幅值用于闭环后的失锁保护。

最终切换继续使用已收敛的 SMO 和 PLL 状态，并在短临界区内设置速度目标、闭环状态与模式。相关代码为 [config.h](User/Module/motor/config.h)、[foc.cpp](User/Module/motor/foc/foc.cpp) 的 SMO_Is_Ready 和 [motor_software.cpp](User/Module/motor/motor_software/motor_software.cpp) 的交接逻辑。

## 5. 速度电流双闭环交接失步的控制变量排查

这一部分的主要问题是开环阶段已经能够维持约 950 RPM，甚至 PLL 也已经收敛，一切换到速度电流双闭环，电机便出现掉速、振荡或失锁。早期实验的闭环持续时间从 500 ms 到数十秒不等。

### 5.1 先检查 PLL 速度波动如何影响速度环

在 Ozone 同一时间轴采集转速目标、rotor_speed、编码器速度和速度 PI 输出。交接后约 5 ms 的某次记录中，目标 950 RPM，速度环用到的估计值约 1123.82 RPM，编码器速度却约 917.37 RPM，速度环给出 -0.3525 A 的目标 q 轴电流（PI 输出乘 MAX_CURRENT）。

![速度环输出出现负值](docs/images/sensorless/loop-negative-current.png)

![同一时刻速度估计偏高，实际已经降速](docs/images/sensorless/loop-speed-mismatch.png)

当时速度环 $K_p=0.001$、MAX_CURRENT=2 A，仅比例项计算约为

$$
(950-1123.82)\times0.001\times2=-0.348\ \mathrm A
$$

与实测输出十分接近。PLL 速度波动确实传递给了电流目标，因此先修改第 3 节中的 PLL 结构和参数。

![修改 PLL 以后速度估计已平滑，仍出现交接后失步](docs/images/sensorless/new-pll-stall.png)

### 5.2 发现 VF 交接时电压指令突然降低

开环 VF 阶段，αβ 电压指令幅值约 0.547，电机正常转动。切换到电流闭环后，电流环 PI 初始积分值接近零，空载电流目标也较小，产生的电压指令可能不足以维持当时的转速。作为对照，需要同时观察 α、β 两轴，因为交接时控制坐标系可能发生旋转。

![初期交接时 αβ 电压指令幅值明显下降](docs/images/sensorless/voltage-drop.png)

第一次增加交接电压补偿以后，αβ 指令能够维持在较高幅值，电机不再立即停止，但实际速度仍然振荡。这说明电压连续性有实际作用，闭环其他动态环节也需要继续排查。

![第一次补偿后 αβ 电压指令维持](docs/images/sensorless/voltage-first-compensation.png)

修改 PLL 结构后，为检验速度波动与电压交接各自的影响，暂时移除补偿。结果电机在约 34 ms 内掉到零速附近，PLL 仍约 953 RPM，速度 PI 输出随后持续为负。

![移除补偿后，编码器快速掉速，估计速度仍维持](docs/images/sensorless/no-compensation-speed.png)

![移除补偿后的速度 PI 输出逐步下降](docs/images/sensorless/no-compensation-current.png)

### 5.3 逐项替换反馈，锁定交接问题

为了尽量只改变一个因素，依次进行了下列对照实验。

| 实验 | 速度反馈 | 角度反馈 | 交接电压补偿 | 结果 |
|---|---|---|---|---|
| A | PLL | PLL | 关闭 | 迅速掉速，PLL 失锁 |
| B | 编码器 | PLL | 关闭 | 速度环能响应真实掉速，PLL 角度仍失锁 |
| C | 编码器 | 编码器 | 关闭 | 可以持续运行，交接时仍有明显掉速 |
| D | 编码器 | 编码器 | 恢复 | 交接掉速幅度明显减小 |
| E | 编码器 | PLL | 恢复 | 可以正常运行，角度短暂扰动后恢复 |
| F | PLL | PLL | 恢复 | 可以交接，但早期参数下仍可能振荡后失锁 |

**实验 B** 仅改用编码器速度，FOC 角度仍来自 PLL。交接后速度 PI 输出已经能够升高，但 PLL 很快失锁，可见单独改善速度反馈无法消除交接时的全部扰动。

![编码器速度反馈，PLL 角度反馈时实际掉速](docs/images/sensorless/encoder-speed-only.png)

![对应的角度误差和电流变化](docs/images/sensorless/encoder-speed-only-angle.png)

**实验 C** 速度和角度均采用编码器，交接时从约 950 RPM 掉到约 590 RPM，随后能够恢复。即使用真实角度和真实速度，交接本身依然会产生转速冲击。

![双编码器反馈时交接掉速但能够恢复](docs/images/sensorless/encoder-both-speed.png)

![对应的 PLL 后台角度误差恢复过程](docs/images/sensorless/encoder-both-recovery.png)

这一步说明即使观测器不参与控制，VF 到电流闭环也存在电压和电流控制状态不匹配的问题。

**实验 D** 恢复交接电压补偿后，实际速度最低约 900 RPM，角度误差最大约 0.32 rad，明显优于未补偿时约 590 RPM 的最低值。该次 Ozone 记录中 αβ 变量显示为零，故主要用实际速度和角度误差评价效果。

![恢复补偿后的交接波形](docs/images/sensorless/encoder-both-compensation.png)

**实验 E** 将角度重新改为 PLL，保留编码器速度和补偿，可以正常运行，约 55 ms 后角度误差仍在较小范围。

![恢复 PLL 角度后的正常运行](docs/images/sensorless/pll-angle-encoder-speed.png)

**实验 F** 再将速度恢复为 PLL，交接可以维持一段时间，但仍可能出现速度振荡。一次记录中，交接后约 187 ms 实际速度降至 724 RPM，PLL 仍为 962 RPM，电角度误差约 1.22 rad。

![恢复完全无感反馈后的失步](docs/images/sensorless/full-sensorless-stall.png)

![失步后速度 PI 输出持续向负方向增长](docs/images/sensorless/full-sensorless-current.png)

因此速度反馈、角度反馈与电压连续性共同决定交接效果。控制变量实验验证了补偿的价值，也说明仍需改善 PLL 跟踪能力和速度环稳定性。

### 5.4 最终采用的交接电压补偿

代码在 Apply_VF_Voltage_Handoff 中实现，主要目的是让 VF 最后一拍的电压与电流闭环第一拍的电压尽可能连续，避免积分从零开始造成欠压。

1. 在第一拍使用当前控制角度将 VF 最后的 αβ 指令 Park 变换为 dq 电压。
2. 执行电流环，得到当前误差对应的比例项和微分项。
3. 预置 d/q 电流 PI 的积分，使其输出尽量接近之前的电压。
4. 如果积分限幅导致 PI 输出仍有差值，记录剩余电压偏差，并在 10 ms 内线性衰减。

数学上，对 d、q 两轴分别计算

$$
I_{\rm init}=\operatorname{clip}(u_{\rm old}-P-D,-I_{\max},I_{\max})
$$

$$
u_{\rm PI}=\operatorname{clip}(P+I_{\rm init}+D,-u_{\max},u_{\max})
$$

$$
\Delta u=u_{\rm old}-u_{\rm PI},\qquad
u=u_{\rm PI}+w\Delta u
$$

电流 PI 积分上限为 0.5，单轴输出限幅为 0.7，最终还经过 SVPWM 矢量限幅。4 kHz 控制频率下 10 ms 对应 40 次更新，补偿系数 $w$ 从 1 向 0 衰减。整个过程中 PI 持续根据电流误差更新。

### 5.5 最后调整速度环

PLL 结构和参数改善后，无感能够维持运行，但速度仍在目标附近周期性振荡，见第 3 节 Kp=192、Ki=18437.57 的无感波形。将速度环的 PI 参数由 0.001 / 0.00005 降到 0.0008 / 0.00004，减小对估计速度波动的响应，实际稳态速度随后稳定在约 940～960 RPM。

![速度环参数调整后稳定运行](docs/images/sensorless/stable-950.png)

此时大幅阶跃降速仍可能引起失锁，后续结合速度斜坡规划解决动态跟踪问题。

## 6. 失锁（失踪）检测

### 6.1 区分真实失步与保护停机

早期多次实验出现实际速度先减小、PLL 尚维持较高速度、角度误差反复回绕，随后反电动势检测触发停机。某次将目标从 950 RPM 直接改为 600 RPM，出现如下波形。

![950→600 RPM 阶跃后实际速度大幅下降](docs/images/sensorless/loss-step.png)

![角度误差持续回绕，滤波后的 Eq 随后下降](docs/images/sensorless/loss-angle.png)

![故障记录 reason=2，Eq 约 1.244 V](docs/images/sensorless/loss-reason.png)

![滤波后的 Eq 缓慢下降并达到保护门槛](docs/images/sensorless/loss-emf.png)

这次波形说明 PLL 已经无法跟踪实际转速，滤波后的反电动势检测随后触发保护。由于检测信号经过低通滤波，其变化存在延迟，单凭该波形还无法断定原始 SMO 与 PLL 哪个环节最先失真。

### 6.2 最终保护阈值

原先 q 轴电动势门槛以交接速度乘 0.7 计算。交接速度提高到 950 RPM 后，相当于将检测门槛同步提高到 665 RPM 的反电动势，低速运行空间受交接参数影响。

后来将失锁检测速度单独定义为 SMO_CHECK_LOSE_SPEED_RPM，实验中曾计划设为 600 RPM，最终工程取 650 RPM，并取消原先的 0.7 倍乘数。

| 保护项 | 最终值 |
|---|---:|
| d 轴反电动势绝对值上限 | 0.4 V |
| q 轴反电动势对应速度下限 | 650 RPM |
| q 轴反电动势实际阈值 | 约 1.225 V |
| 检测周期 | 1 ms |
| dq 检测滤波系数 | 0.005 |
| 闭环初始保护等待 | 500 ms |

由 7 极对数和永磁磁链 0.00257 Wb 得到

$$
E_{q,\min}=650\frac{2\pi}{60}\times7\times0.00257
\approx1.225\ \mathrm V
$$

reason 的位 0 为 d 轴超限（值 1），位 1 为 q 轴不足（值 2），同时触发为 3。触发时保存 dq 电动势和 PLL 电角速度，之后撤掉 PWM。等待期间仍持续更新检测滤波状态。

## 7. 最终变速实验及波形

仅增加 PLL 自然频率可以改善动态跟踪，但速度指令阶跃过大时，真实电机的减速可能超过 PLL 的跟踪能力。最终通过斜坡限制速度环内部目标的变化率，减小突变。

![加入斜坡前已可跟踪 100 RPM 降速阶跃，但仍有超调](docs/images/sensorless/step-100.png)

最终设置加减速斜率为 2000 RPM/s，速度环 1 kHz，每次最多改变目标 2 RPM。VF/IF 切入速度电流环时，斜坡从开环指令速度开始，其他模式切入时从当时反馈速度开始，避免速度规划自身产生初始突变。

理论上，950→700 RPM 的指令斜坡耗时 125 ms，700→1100 RPM 的指令斜坡耗时 200 ms。

![950→700 RPM，编码器与 PLL 速度均平稳降至目标附近](docs/images/sensorless/ramp-950-700.png)

![700→1100 RPM，编码器与 PLL 速度随加速过程跟踪](docs/images/sensorless/ramp-700-1100.png)

两张最终波形中，指令目标直接改变，实际电机和估计速度沿斜坡变化，最终分别稳定在 700 RPM 和 1100 RPM 附近，完成了此前容易导致失锁的较大速度变化。

当前配置 MOTOR_FEEDBACK_MODE 为 MOTOR_FEEDBACK_SENSORLESS，SENSORLESS_ENCODER_SPEED_TEST 和 SENSORLESS_ENCODER_ANGLE_TEST 均为 0，闭环角度和速度都来自 PLL。编码器波形继续作为实际速度与角度的实验对照。当前工程初始化仍包含编码器初始化及零点校准，本次实验验证的是运行中的无感速度电流双闭环。

最终参数为 PLL Kp 230.4、连续 Ki 26550，速度 PI Kp 0.0008、离散 Ki 0.00004，启动交接 950 RPM、闭环目标斜率 2000 RPM/s。最终版本为 2.1.0（5c515a9）。

