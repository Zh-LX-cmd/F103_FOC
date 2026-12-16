# VES的PLL和我一开始写的PLL连续时间分析（数学排版版）

> 对比对象：VESC 磁链观测器 + PLL，以及自研 SMO（滑模观测器）+ PLL。本文以此前讨论的代码和文章为依据，重点学习连续时间数学模型、传递函数、零极点、自然频率、阻尼比、稳定性、频率响应和带宽。沿用原文章的数学推导思路，对原文不严谨的结论进行修正；不展开离散特征方程、噪声统计或后续参数调试章节。

> 数学排版版：采用 LaTeX 公式，建议用支持数学公式的 Markdown 阅读器打开；如不支持，请直接阅读同名 PDF。

## 1. PLL 基本原理

锁相环（Phase-Locked Loop，PLL）是一种通过角度误差反馈，使估计角度跟踪输入角度并估计速度的闭环系统。

基本结构：

```text
输入角度 → 鉴相器 → PI 环路滤波器 → 角度积分器 → 估计角度
             ↑                                  │
             └────────────── 负反馈 ──────────────┘
```

- 鉴相器：计算输入角度与估计角度之间的误差。
- PI 环路滤波器：根据误差产生角速度校正量。
- 角度积分器：将角速度积分为角度。

统一符号：

| 符号 | 含义 |
|---|---|
| $\theta_{\mathrm{in}}$ | 观测器提供的输入电角度 |
| $\hat\theta$ | PLL 估计电角度 |
| $e$ | 鉴相误差，单位 rad |
| $I$ | PI 积分状态，单位 rad/s |
| $u$ | 完整 PI 输出，单位 rad/s |
| $K_p$ | 连续比例增益，单位 $s^{-1}$ |
| $K_i$ | 连续积分增益，单位 $s^{-2}$ |
| $T_s$、$f_s$ | PLL 更新周期（s）、更新频率（Hz） |

理想情况下：

$$
\begin{gathered}
e=\theta_{\mathrm{in}}-\hat{\theta} \\
u=K_p e+I \\
\frac{dI}{dt}=K_i e
\end{gathered}
$$

匀速锁定后，角度误差趋于零，积分状态和完整 PI 输出均趋于输入电角速度。PLL 无法消除观测器自身的固定角度偏差。

### 1.1 为什么要有两个积分状态？

PI（比例积分控制器）中的比例项 P = $K_p$·e 根据当前误差立即调整，积分项 I 则不断累积误差：

$$
\begin{gathered}
I(t)=I(0)+\int_0^t K_i e(\xi)\,d\xi \\
u(t)=K_p e(t)+I(t)
\end{gathered}
$$

u 是用于推动角度变化的完整 PI 输出。角度由这个量积分得到：

$$
\hat{\theta}(t)=\hat{\theta}(0)+\int_0^t u(\xi)\,d\xi
$$

其中 ξ 是积分变量。可以看出，环路内部包含两个积分环节：一个累积误差形成速度积分状态 I，一个累积完整 PI 输出形成角度 $\hat\theta$。因此它可以建立二阶数学模型。二阶是指描述内部动态需要两个独立状态，或等价地，一个二阶微分方程。

### 1.2 匀速跟踪为何能够做到零角度误差？

如果输入角度持续以恒定角速度 ω_in 增长，锁定后估计速度也应保持不变：

$$
\frac{dI}{dt}=K_i e=0
$$

Ki 为正，因此持续锁定时 e = 0。这时比例校正项消失：

$$
\begin{gathered}
u=I=\omega_{\mathrm{in}} \\
\frac{d\hat{\theta}}{dt}=\omega_{\mathrm{in}}
\end{gathered}
$$

这个结论并不意味着输入必须是零转速。即使电机以很高的恒定电角速度旋转，只要观测器输入可靠、PLL 已锁定且没有饱和，也可以满足这一条件。

## 2. 鉴相方式

### 2.1 VESC：磁链角度直接鉴相

磁链观测器输出 $\psi_\alpha$、$\psi_\beta$，分别为静止坐标系中的磁链分量。

$$
\theta_{\mathrm{in}}=\operatorname{atan2}(\psi_\beta,\psi_\alpha)
$$

$$
e=\operatorname{wrap}(\theta_{\mathrm{in}}-\hat{\theta},[-\pi,\pi))
$$

角度归一化用于避免跨越周期边界时产生错误的大角度差。

### 2.2 自研：SMO 反电动势鉴相

滑模观测器估计反电动势，利用 PLL 估计角度进行 Park 变换（将静止坐标系矢量投影到旋转 dq 坐标系），得到 d、q 轴反电动势。

根据自研代码：

$$
e=-\frac{\hat e_d}{\hat\omega_e\psi_f+\varepsilon}
$$

其中 $\hat e_d$ 为 d 轴反电动势估计值，$\psi_f$ 为永磁体磁链，$\varepsilon$ 为防止分母为零的小量。

### 2.3 SMO 的 d 轴反电动势为何能够反映角度误差？

采用与上述误差符号一致的反电动势及 Park 变换约定，假设理想永磁反电动势为：

$$
\begin{gathered}
e_\alpha=-\omega_e\psi_f\sin(\theta_{\mathrm{in}}) \\
e_\beta=\omega_e\psi_f\cos(\theta_{\mathrm{in}})
\end{gathered}
$$

其中 ω_e 是输入反电动势对应的电角速度。Park 变换的 d 轴投影为：

$$
e_d=e_\alpha\cos\hat\theta+e_\beta\sin\hat\theta
$$

代入两轴反电动势：

$$
\begin{gathered}
e_d=-\omega_e\psi_f\sin(\theta_{\mathrm{in}})\cos\hat\theta \\
\quad+\omega_e\psi_f\cos(\theta_{\mathrm{in}})\sin\hat\theta
\end{gathered}
$$

利用正弦差角公式 sin(A−B) = sin(A)cos(B)−cos(A)sin(B)：

$$
e_d=-\omega_e\psi_f\sin(\theta_{\mathrm{in}}-\hat\theta)
$$

定义真实输入与估计角度之差 Δθ = θ_in − $\hat\theta$。假设 SMO 能够准确估计两轴反电动势，则 $\hat e_d$ ≈ e_d，代入自研鉴相公式：

$$
e\approx\frac{\omega_e\psi_f}{\hat\omega_e\psi_f+\varepsilon}\sin(\Delta\theta)
$$

这里包含两项近似条件：第一，估计电角速度 $\hat\omega_e$ 接近 ω_e，且反电动势分母的绝对值远大于保护小量 ε；第二，PLL 接近锁定，Δθ 足够小。

为什么小角度可以近似？正弦的泰勒展开（在零点附近将函数表达为幂级数）为：

$$
\sin x=x-\frac{x^3}{6}+\frac{x^5}{120}-\cdots
$$

当 x 很小时，三次项、五次项比一次项小得多。例如 0.1 rad 对应的正弦值为 0.099833，故可以忽略高次项。

$$
\begin{gathered}
\sin x\approx x\quad(x\text{ 使用弧度}) \\
e\approx\Delta\theta
\end{gathered}
$$

| 项目 | VESC | 自研 PLL |
|---|---|---|
| 鉴相输入 | 磁链估计角度 | SMO 估计反电动势 |
| 鉴相方式 | 角度直接相减 | d 轴反电动势归一化 |
| 鉴相误差 | 直接角度差 | 接近锁定时近似角度差 |
| 主要注意事项 | 角度周期边界 | 低速分母过小、反转符号、SMO 相位偏差 |

自研归一化中的 $\varepsilon$ 并不能有效抑制低速噪声，也不能保证负转速下分母始终非零。因此本文的数学分析只讨论锁定点附近、未限幅、鉴相增益约为 1 的 PLL 本体，不把整个磁链观测器或 SMO 的动态特性包含在内。

## 3. 两种 PLL 的代码与连续时间数学模型

### 3.1 从代码理解变量的真实含义

先看两份核心代码（省略角度回绕、积分限幅和其他保护）。

**VESC：先更新角度，再更新积分状态**

```cpp
float error = phase - pll_phase;
utils_norm_angle_rad(&error);

// 此时 speed 还是旧积分状态
pll_phase += (pll_speed + Kp * error) * dt;
pll_speed += Ki * error * dt;
```

**自研 PLL：先更新积分，再计算完整 PI 输出**

```cpp
// 初始化时 config.Ki = Ki * MOTOR_ADC_DT;

// 以下为 pll_pid.calc() 内部的核心逻辑
p_term = config.Kp * error;
integral += config.Ki * error;
output = p_term + integral;

// PLL 外层
pll_hat_speed_e = output;
pll_hat_theta_e += pll_hat_speed_e * MOTOR_ADC_DT;
```

虽然两个程序都使用了名为 speed 的变量，但它们的含义不同：

| 数学量 | VESC | 自研 PLL |
|---|---|---|
| 估计角度 $\hat\theta$ | pll_phase | pll_hat_theta_e |
| 积分状态 I | pll_speed | integral |
| 比例项 P | Kp × error | p_term |
| 完整 PI 输出 u | pll_speed + Kp × error（角度更新时） | output |
| 对外的速度输出 | I | P + I |

关键在于：**VESC 也使用 P + I 更新角度，只是将积分状态 I 单独作为速度估计输出。** 自研代码使用完整 PI 输出同时更新角度和对外输出速度。

### 3.2 两种更新顺序如何得到相同的连续模型？

状态方程是描述系统内部变量如何随时间变化的方程。在这里需要关注两个状态：估计角度 $\hat\theta$ 和积分状态 I。

用 k 表示一次 PLL 更新开始前的采样时刻，$T_s$ 表示更新周期，e[k] 表示当前角度误差。

**VESC 的积分状态：**

$$
I[k+1]=I[k]+K_i e[k]T_s
$$

移项、两边除以 $T_s$：

$$
\frac{I[k+1]-I[k]}{T_s}=K_i e[k]
$$

当 $T_s$ 趋近于 0，根据导数的定义：

$$
\frac{dI}{dt}=K_i e
$$

VESC 在积分状态更新以前计算角度，所以角度递推式使用 I[k]：

$$
\hat\theta[k+1]=\hat\theta[k]+(I[k]+K_p e[k])T_s
$$

同样移项并除以 $T_s$：

$$
\frac{\hat\theta[k+1]-\hat\theta[k]}{T_s}=I[k]+K_p e[k]
$$

得到连续角度方程：

$$
\frac{d\hat\theta}{dt}=I+K_p e
$$

**自研 PLL 的积分状态：**

初始化时 config.Ki = $K_i$·$T_s$，所以虽然 PID 内部没有再次乘 dt，但实际积分方程仍为：

$$
I[k+1]=I[k]+K_i e[k]T_s
$$

因此它的连续积分方程与 VESC 相同：

$$
\frac{dI}{dt}=K_i e
$$

自研代码的角度更新使用新积分 I[k+1]：

$$
\hat\theta[k+1]=\hat\theta[k]+(I[k+1]+K_p e[k])T_s
$$

将 I[k+1] 的表达式代入：

$$
\begin{gathered}
\hat\theta[k+1]=\hat\theta[k]+(I[k]+K_i e[k]T_s+K_p e[k])T_s \\
\frac{\hat\theta[k+1]-\hat\theta[k]}{T_s}=I[k]+K_p e[k]+K_i e[k]T_s
\end{gathered}
$$

其中最后一项 $K_i$·e[k]·$T_s$ 是使用新积分产生的额外项。令 $T_s$ 趋近于 0，在 $K_i$ 和 e 有限的情况下，该项随之趋于 0。

因此：

$$
\frac{d\hat\theta}{dt}=I+K_p e
$$

**两者最终得到相同的连续时间状态方程：**

$$
\begin{gathered}
e(t)=\theta_{\mathrm{in}}(t)-\hat\theta(t) \\
\frac{d\hat\theta}{dt}=I(t)+K_p e(t) \\
\frac{dI}{dt}=K_i e(t)
\end{gathered}
$$

这就是后续连续传递函数及特征方程具有相同分母的根本原因。两份代码在有限采样周期下仍不完全等价，但本文不进一步推导离散模型。

### 3.3 为什么速度输出不同，状态方程却相同？

输出方程描述的是从系统内部选取哪一个量用于后续控制，不一定等于系统内部的某个状态。

```text
                         ┌────────── omega_V = I（VESC）
                         │
角度误差 e ────── 积分环节 Ki ── I ──┐
          │                          ├─ 相加 ── u ── 角度积分器 ── theta_hat
          └────── 比例环节 Kp ── P ──┘          │
                                               └── omega_S = u（自研）
```

因此两种 PLL 的输出为：

$$
\begin{gathered}
\text{VESC:}\quad \hat\omega_V=I \\
\text{自研:}\quad \hat\omega_S=I+K_p e \\
\frac{d\hat\theta}{dt}=I+K_p e\quad\text{（两者相同）}
\end{gathered}
$$

只要当前存在角度误差，两个速度输出就可能不同：

$$
\hat\omega_S-\hat\omega_V=K_p e
$$

例如 $K_p$ = 2000、e = 0.1 rad、I = 1000 rad/s，VESC 输出 1000 rad/s，自研输出 1200 rad/s，但在连续模型中二者都以 1200 rad/s 的角度变化率进行角度校正。

## 4. 连续时间传递函数、零点和极点

### 4.1 拉普拉斯变换与传递函数

我们已经用时域微分方程说明了 PLL 如何工作。传递函数是在线性、零初始条件下，输出的拉普拉斯变换与输入的拉普拉斯变换之比。它把微分与积分关系变成代数表达式，便于分析系统动态。

拉普拉斯变换是一种把时间函数变换到复数变量 s 所在的域中的数学操作：

$$
\begin{gathered}
F(s)=\mathcal{L}\{f(t)\}=\int_0^\infty f(t)e^{-st}\,dt \\
s=\sigma+j\omega,\qquad j^2=-1
\end{gathered}
$$

其中 σ 是实部，ω 是虚部对应的角频率。常用性质：

$$
\begin{gathered}
\mathcal{L}\left\{\frac{df}{dt}\right\}=sF(s)-f(0) \\
\text{零初始条件下：}\quad \mathcal{L}\left\{\frac{df}{dt}\right\}=sF(s) \\
\text{从零时刻积分：}\quad \mathcal{L}\left\{\int_0^t f(\xi)\,d\xi\right\}=\frac{F(s)}{s}
\end{gathered}
$$

下面用大写符号分别表示相应的拉普拉斯变换：

| 时域变量 | 拉普拉斯域变量 |
|---|---|
| 输入角度 θ_in(t) | $\Theta_{\mathrm{in}}(s)$ |
| 估计角度 $\hat\theta(t)$ | $\hat\Theta(s)$ |
| 角度误差 e(t) | $E(s)$ |
| 积分状态 I(t) | $J(s)$ |
| 完整 PI 输出 u(t) | $U(s)$ |
| 输入角速度 ω_in(t) | $\Omega_{\mathrm{in}}(s)$ |
| VESC、自研的速度输出 | $\hat\Omega_V(s),\ \hat\Omega_S(s)$ |

这里把积分状态的拉普拉斯变换记为 J(s)，避免与时域变量 I 混淆。以下采用零初始扰动；它不要求运行中的电机实际转速为零。

### 4.2 角度传递函数的详细推导

这个推导沿用原文章第 4.3 节（PDF 第 17～18 页）的方程变换、通分与消元顺序。

从第 3 章的三个连续方程出发：

$$
\begin{gathered}
e=\theta_{\mathrm{in}}-\hat\theta \quad (4\text{-}1) \\
\frac{d\hat\theta}{dt}=I+K_p e \quad (4\text{-}2) \\
\frac{dI}{dt}=K_i e\quad(4\text{-}3)
\end{gathered}
$$

**第一步：分别对三个方程进行拉普拉斯变换。**

式 (4-1) 没有微分运算，所以：

$$
E(s)=\Theta_{\mathrm{in}}(s)-\hat\Theta(s)
$$

对积分状态方程 (4-3) 变换。由零初始条件下求导等于乘 s：

$$
sJ(s)=K_i E(s)
$$

两边除以 s：

$$
J(s)=\frac{K_i}{s}E(s)
$$

对角度更新方程 (4-2) 变换：

$$
s\hat\Theta(s)=J(s)+K_p E(s)
$$

**第二步：消去积分状态 J(s)。**

把 J(s) 的表达式代入：

$$
s\hat\Theta(s)=\frac{K_i}{s}E(s)+K_p E(s)
$$

提取公共因子 E(s)，并对括号中的比例与积分项通分：

$$
\begin{gathered}
s\hat\Theta(s)=\left(\frac{K_i}{s}+K_p\right)E(s) \\
s\hat\Theta(s)=\frac{K_p s+K_i}{s}E(s)
\end{gathered}
$$

**第三步：消去角度误差 E(s)。**

把 E(s) = Θ_in(s) − $\hat\Theta(s)$ 代入：

$$
s\hat\Theta(s)=\frac{K_p s+K_i}{s}\left[\Theta_{\mathrm{in}}(s)-\hat\Theta(s)\right]
$$

两边同时乘 s：

$$
s^2\hat\Theta(s)=(K_p s+K_i)\left[\Theta_{\mathrm{in}}(s)-\hat\Theta(s)\right]
$$

展开右边：

$$
\begin{gathered}
s^2\hat\Theta(s)=(K_p s+K_i)\Theta_{\mathrm{in}}(s) \\
\quad -(K_p s+K_i)\hat\Theta(s)
\end{gathered}
$$

将含 $\hat\Theta(s)$ 的项移到左边，提取公共因子：

$$
\begin{gathered}
s^2\hat\Theta(s)+(K_p s+K_i)\hat\Theta(s) \\
\quad =(K_p s+K_i)\Theta_{\mathrm{in}}(s) \\
(s^2+K_p s+K_i)\hat\Theta(s) \\
\quad =(K_p s+K_i)\Theta_{\mathrm{in}}(s)
\end{gathered}
$$

**第四步：整理为输出与输入的比值。**

定义公共分母 D(s)：

$$
D(s)=s^2+K_p s+K_i
$$

得到闭环角度传递函数：

$$
\boxed{H_\theta(s)=\frac{\hat\Theta(s)}{\Theta_{\mathrm{in}}(s)}=\frac{K_p s+K_i}{s^2+K_p s+K_i}}
$$

这就是 VESC 和自研 PLL 共同的角度传递函数。

### 4.3 VESC 的速度传递函数

这里一定要先区分两个输入：

- 角度输入 Θ_in(s)：单位为角度。
- 速度输入 Ω_in(s)：来自输入角度对时间的求导，零初始扰动时 Ω_in(s) = s·Θ_in(s)。

VESC 输出的是积分状态 I，因此 $\hat\Omega_V(s)$ = J(s)。先求输入角度到速度输出的传递函数，再将输入换成速度。

根据前面推导出的角度传递函数：

$$
\hat\Theta(s)=\frac{K_p s+K_i}{D(s)}\Theta_{\mathrm{in}}(s)
$$

代入鉴相误差：

$$
\begin{gathered}
E(s)=\Theta_{\mathrm{in}}(s)-\hat\Theta(s) \\
=\left[1-\frac{K_p s+K_i}{D(s)}\right]\Theta_{\mathrm{in}}(s) \\
=\frac{D(s)-(K_p s+K_i)}{D(s)}\Theta_{\mathrm{in}}(s) \\
=\frac{s^2}{D(s)}\Theta_{\mathrm{in}}(s)
\end{gathered}
$$

所以角度误差传递函数为：

$$
H_e(s)=\frac{E(s)}{\Theta_{\mathrm{in}}(s)}=\frac{s^2}{D(s)}
$$

再代入积分状态方程 J(s) = ($K_i$/s)·E(s)：

$$
\begin{gathered}
\hat\Omega_V(s)=\frac{K_i}{s}\frac{s^2}{D(s)}\Theta_{\mathrm{in}}(s) \\
=\frac{K_i s}{D(s)}\Theta_{\mathrm{in}}(s)
\end{gathered}
$$

到这里得到的是**角度到速度**的传递函数：

$$
\frac{\hat\Omega_V(s)}{\Theta_{\mathrm{in}}(s)}=\frac{K_i s}{s^2+K_p s+K_i}
$$

若改为速度作为输入，因为 Ω_in(s) = s·Θ_in(s)，所以：

$$
\begin{gathered}
H_V(s)=\frac{\hat\Omega_V(s)}{\Omega_{\mathrm{in}}(s)} \\
=\frac{K_i s}{D(s)}\frac{1}{s} \\
=\boxed{\frac{K_i}{s^2+K_p s+K_i}}
\end{gathered}
$$

这就是 VESC 速度到速度的传递函数，具有标准二阶低通形式。

**原文需要修正的地方：**原文第 4.10 节（PDF 第 22 页）将分子为 $K_i$ 的传递函数标作速度相对于输入角度的关系，实际上该式是速度相对于输入速度的关系。若输入确实为角度，分子必须有 $K_i$·s，否则物理单位与数学变换均不正确。

### 4.4 自研 PLL 的速度传递函数

自研输出的是完整 PI 输出：

$$
\hat\omega_S(t)=I(t)+K_p e(t)
$$

进行拉普拉斯变换：

$$
\begin{gathered}
\hat\Omega_S(s)=J(s)+K_p E(s) \\
=\left(\frac{K_i}{s}+K_p\right)E(s) \\
=\frac{K_p s+K_i}{s}E(s)
\end{gathered}
$$

将前面得到的误差 E(s) = [s²/D(s)]·Θ_in(s) 代入：

$$
\begin{gathered}
\hat\Omega_S(s)=\frac{K_p s+K_i}{s}\frac{s^2}{D(s)}\Theta_{\mathrm{in}}(s) \\
=\frac{s(K_p s+K_i)}{D(s)}\Theta_{\mathrm{in}}(s)
\end{gathered}
$$

因此输入角度到自研速度的传递函数为：

$$
\frac{\hat\Omega_S(s)}{\Theta_{\mathrm{in}}(s)}=\frac{s(K_p s+K_i)}{D(s)}
$$

同样利用 Ω_in(s) = s·Θ_in(s)，得到速度到速度传递函数：

$$
\begin{gathered}
H_S(s)=\frac{\hat\Omega_S(s)}{\Omega_{\mathrm{in}}(s)} \\
=\boxed{\frac{K_p s+K_i}{s^2+K_p s+K_i}}
\end{gathered}
$$

另一个验证方式：自研输出速度本身就是角度变化率，因此 $\hat\Omega_S(s)$ = s·$\hat\Theta(s)$。输入、输出同时求导，求比值时 s 抵消，速度传递函数便与角度传递函数相同：

$$
H_S(s)=\frac{s\hat\Theta(s)}{s\Theta_{\mathrm{in}}(s)}=H_\theta(s)
$$

### 4.5 三组传递函数汇总

令 D(s) = s² + $K_p$·s + $K_i$：

| 输入 → 输出 | VESC | 自研 PLL |
|---|---|---|
| 角度 → 角度 | $\frac{K_p s+K_i}{D(s)}$ | 相同 |
| 速度 → 速度 | $\frac{K_i}{D(s)}$ | $\frac{K_p s+K_i}{D(s)}$ |
| 角度 → 速度 | $\frac{K_i s}{D(s)}$ | $\frac{s(K_p s+K_i)}{D(s)}$ |
| 角度 → 角度误差 | $\frac{s^2}{D(s)}$ | 相同 |

**结论：**在相同的连续线性模型下，两者角度传递函数相同，速度传递函数的分母相同、分子不同。速度估计差别并非来源于自然频率或阻尼比不同，而是来源于输出中是否包含比例项。

### 4.6 什么是零点？如何计算？

将任意有理传递函数写成 H(s) = N(s)/D(s)。N(s) 是分子多项式，D(s) 是分母多项式。约去公共因子后，能使 N(s) = 0 的有限 s 值就叫零点。

例如 H(s) = (s + 2)/[(s + 1)(s + 3)]，其零点为 −2。注意零点是复频域中的位置，不表示实际输入频率为 −2 Hz 时输出就会变成零。

对于两种 PLL 的角度传递函数：

$$
\begin{gathered}
N(s)=K_p s+K_i \\
N(s)=0\ \Longrightarrow\ K_p s+K_i=0 \\
s_z=-\frac{K_i}{K_p}
\end{gathered}
$$

因此 $K_p$、$K_i$ 为正时，两者均有一个负实零点。

VESC 速度到速度传递函数的分子是常数 $K_i$，只要 $K_i$ > 0，就不可能等于零，所以它没有有限零点。自研速度到速度传递函数的分子则与角度相同，具有一个零点 −$K_i$/$K_p$。

但是如果输入选为角度，两个测速通道的分子都会多一个 s，所以它们都会增加一个原点零点。原点零点意味着固定角度（非旋转输入）最终对应零速度。

| 传递函数 | VESC 零点 | 自研 PLL 零点 |
|---|---|---|
| 角度 → 角度 | $-\frac{K_i}{K_p}$ | $-\frac{K_i}{K_p}$ |
| 速度 → 速度 | 无有限零点 | $-\frac{K_i}{K_p}$ |
| 角度 → 速度 | 0 | $0,\ -\frac{K_i}{K_p}$ |

### 4.7 什么是特征方程和极点？为什么由分母决定？

特征方程描述没有外部扰动输入时系统自身的自然变化。极点描述这种变化的指数形式。

从共同状态方程出发，将输入扰动设为零：

$$
\begin{gathered}
\theta_{\mathrm{in}}=0,\quad e=-\hat\theta \\
\frac{d\hat\theta}{dt}=I-K_p\hat\theta \\
\frac{dI}{dt}=-K_i\hat\theta
\end{gathered}
$$

对角度方程求导：

$$
\begin{gathered}
\frac{d^2\hat\theta}{dt^2}=\frac{dI}{dt}-K_p\frac{d\hat\theta}{dt} \\
=-K_i\hat\theta-K_p\frac{d\hat\theta}{dt}
\end{gathered}
$$

整理得到齐次微分方程，即没有外部输入的微分方程：

$$
\frac{d^2\hat\theta}{dt^2}+K_p\frac{d\hat\theta}{dt}+K_i\hat\theta=0
$$

假设系统存在形如 $\hat\theta(t)$ = C·exp(st) 的非零自然响应，其中 C 为常数。对它求一次和二次导数：

$$
\begin{gathered}
\frac{d\hat\theta}{dt}=sCe^{st} \\
\frac{d^2\hat\theta}{dt^2}=s^2Ce^{st}
\end{gathered}
$$

代入齐次微分方程并提取公共因子：

$$
Ce^{st}(s^2+K_p s+K_i)=0
$$

因为考虑的是非零自然响应，所以必须有：

$$
\boxed{s^2+K_p s+K_i=0}
$$

这就是 PLL 的连续时间特征方程，恰好对应传递函数中公共分母 D(s) = 0。

一般而言，传递函数极点应在约分后判断；若发生极零抵消，输入输出传递函数可能隐藏内部状态的某个极点。本例 $K_p$、$K_i$ > 0 时，角度及速度通道不存在精确极零抵消。因为将零点 s = −$K_i$/$K_p$ 代入 D(s)，得到 $K_i^2$/$K_p^2$ > 0，并不为零。

**求极点：**

对一元二次方程 ax² + bx + c = 0，求根公式为：

$$
x_{1,2}=\frac{-b\pm\sqrt{b^2-4ac}}{2a}
$$

代入 a = 1、b = $K_p$、c = $K_i$：

$$
s_{1,2}=\frac{-K_p\pm\sqrt{K_p^2-4K_i}}{2}
$$

两种 PLL 的连续特征方程相同，所以在相同 $K_p$、$K_i$ 的情况下，它们的连续极点相同。零点和极点不是同一个概念；极点相同也不保证所有输出响应相同。

## 5. 自然角频率、阻尼比与稳定性

### 5.1 自然角频率和阻尼比的定义

自然角频率 $\omega_n$ 指系统在无阻尼条件下的固有振荡角频率，单位 rad/s。

阻尼比 ζ 是实际阻尼相对于临界阻尼的比例，无量纲，用于划分二阶系统自然响应的衰减及振荡类型。

以弹簧振子为例，无阻尼时会持续振荡，增加阻尼后振荡逐渐衰减；阻尼继续增大，则可能不再产生振荡。PLL 虽然没有机械弹簧，其二阶误差方程与这种数学结构相同。

### 5.2 为什么 PLL 的自然角频率是 $\sqrt{K_i}$？

标准二阶系统的齐次微分方程为：

$$
\frac{d^2x}{dt^2}+2\zeta\omega_n\frac{dx}{dt}+\omega_n^2x=0
$$

其对应的特征方程是：

$$
s^2+2\zeta\omega_n s+\omega_n^2=0
$$

为什么常数项写成 $\omega_n^2$？考虑没有阻尼，即 ζ = 0：

$$
\frac{d^2x}{dt^2}+\omega_n^2 x=0
$$

它的解可以写成：

$$
x(t)=A\cos(\omega_n t)+B\sin(\omega_n t)
$$

求两次导数就会得到 d²x/dt² = −$\omega_n^2$·x，确实满足上述方程。因此 $\omega_n$ 是该系统无阻尼时的振荡角频率。

我们的 PLL 特征方程是：

$$
\begin{gathered}
\text{PLL:}\quad s^2+K_p s+K_i=0 \\
\text{标准二阶:}\quad s^2+2\zeta\omega_n s+\omega_n^2=0
\end{gathered}
$$

对应项的系数相等：

$$
\begin{gathered}
\omega_n^2=K_i \\
2\zeta\omega_n=K_p
\end{gathered}
$$

由第一式取正平方根：

$$
\boxed{\omega_n=\sqrt{K_i}}
$$

由第二式解出阻尼比：

$$
\boxed{\zeta=\frac{K_p}{2\omega_n}=\frac{K_p}{2\sqrt{K_i}}}
$$

一个振荡周期为 2π rad，所以用 Hz 表示的自然频率为：

$$
f_n=\frac{\omega_n}{2\pi}=\frac{\sqrt{K_i}}{2\pi}
$$

反过来，若给定自然频率和阻尼比：

$$
\begin{gathered}
K_i=\omega_n^2=(2\pi f_n)^2 \\
K_p=2\zeta\omega_n=4\pi\zeta f_n
\end{gathered}
$$

自研 PID 配置中的 config.Ki 已经乘了采样周期；上面公式必须使用乘 $T_s$ 之前的连续积分增益 $K_i$。

自然频率描述 PLL 的固有动态时间尺度，并不是电机的实际旋转频率，也不必等于 PLL 的实际 −3 dB 带宽。

### 5.3 用自然角频率和阻尼比表示极点

之前的求根公式：

$$
s_{1,2}=\frac{-K_p\pm\sqrt{K_p^2-4K_i}}{2}
$$

将 $K_p$ = 2ζ·$\omega_n$，$K_i$ = $\omega_n^2$ 代入：

$$
\begin{gathered}
s_{1,2}=\frac{-2\zeta\omega_n\pm\sqrt{4\zeta^2\omega_n^2-4\omega_n^2}}{2} \\
=\frac{-2\zeta\omega_n\pm2\omega_n\sqrt{\zeta^2-1}}{2} \\
=-\zeta\omega_n\pm\omega_n\sqrt{\zeta^2-1}
\end{gathered}
$$

因此，极点究竟是实数还是复数，取决于根号内的 ζ² − 1：

**欠阻尼（0 < ζ < 1）：**

$$
s_{1,2}=-\zeta\omega_n\pm j\omega_n\sqrt{1-\zeta^2}
$$

两个极点是一对共轭复数，自然响应具有振荡项。实际衰减振荡角频率为：

$$
\omega_d=\omega_n\sqrt{1-\zeta^2}
$$

**临界阻尼（ζ = 1）：**

$$
s_1=s_2=-\omega_n
$$

两个极点重合。自然响应包括 exp(−$\omega_n$t) 和 t·exp(−$\omega_n$t)，没有正弦振荡。

**过阻尼（ζ > 1）：**

$$
\begin{gathered}
s_1=-\zeta\omega_n+\omega_n\sqrt{\zeta^2-1} \\
s_2=-\zeta\omega_n-\omega_n\sqrt{\zeta^2-1}
\end{gathered}
$$

两个极点为不同负实数，自然响应为两个指数项的叠加。靠近虚轴的极点称为慢极点，远离虚轴的称为快极点。

| 阻尼类型 | 极点形式 | 自然响应特性 |
|---|---|---|
| 欠阻尼 | 一对共轭复极点 | 衰减振荡 |
| 临界阻尼 | 两个重合负实极点 | 无正弦振荡 |
| 过阻尼 | 两个不同负实极点 | 两种指数衰减 |

这里说的是内部自然响应，不应直接推断所有输出的阶跃响应都不超调。传递函数的零点会影响实际输出波形。

### 5.4 为什么极点实部为负，系统就稳定？

渐近稳定是指系统受到初始扰动后，其状态偏差随着时间增长最终趋于零。

从拉普拉斯变换的定义可以得到：

$$
\mathcal L\{e^{at}\}=\frac{1}{s-a}
$$

对应传递函数 1/(s−a) 的极点为 s = a。因此在时域，自然响应的指数项形如 exp(at)。

对于复数极点 a = σ + jω：

$$
\begin{gathered}
e^{at}=e^{\sigma t}e^{j\omega t} \\
=e^{\sigma t}[\cos(\omega t)+j\sin(\omega t)]
\end{gathered}
$$

正弦、余弦决定振荡；指数 exp(σt) 决定振荡幅值的变化。

| 极点实部 σ | 指数项随时间的变化 |
|---|---|
| σ < 0 | exp(σt) 趋于 0 |
| σ = 0 | 指数项保持不变（重根可能产生增长） |
| σ > 0 | exp(σt) 发散 |

所以对该连续线性系统，要让所有自然响应最终消失，需要所有内部极点的实部严格小于 0。

### 5.5 证明 $K_p$、$K_i$ 为正时 PLL 连续线性模型稳定

从特征方程的两个根出发：

$$
s_{1,2}=\frac{-K_p\pm\sqrt{K_p^2-4K_i}}{2}
$$

假设 $K_p$ > 0、$K_i$ > 0，分三种情况：

1. $K_p^2$ < 4$K_i$：判别式为负，两根是共轭复数，两者实部均为 −$K_p$/2 < 0。
2. $K_p^2$ = 4$K_i$：两根重合，均为 −$K_p$/2 < 0。
3. $K_p^2$ > 4$K_i$：两根为实数。由于 $K_i$ > 0，故 √($K_p^2$ − 4$K_i$) < $K_p$。即使选择正号，分子 −$K_p$ + √($K_p^2$ − 4$K_i$) 仍小于 0；负号对应的根也小于 0。

因此全部极点都在左半平面。

反过来，两个根的和为 −$K_p$，乘积为 $K_i$。如果两个根都是负实数，或者是一对实部为负的共轭复数，则根的和严格为负、乘积严格为正，所以必然 $K_p$ > 0 且 $K_i$ > 0。

综上，这个理想连续二阶 PLL 渐近稳定的充要条件为：

$$
\boxed{K_p>0,\quad K_i>0}
$$

这个证明不意味着任何正增益的实际 MCU PLL 均稳定。SMO 归一化、角度周期性、采样更新、限幅等因素不在此连续线性模型中。

### 5.6 如何估算收敛速度？

时间常数 τ 是指数衰减至初始幅值的约 36.8% 所需的时间。对于实部为 σ < 0 的极点：

$$
\tau=\frac{1}{|\sigma|}
$$

因为 exp(−1) ≈ 0.368。当衰减到 5% 时：

$$
\begin{gathered}
e^{-t/\tau}=0.05 \\
\frac{t}{\tau}=-\ln(0.05)\approx2.996 \\
t\approx3\tau
\end{gathered}
$$

对于欠阻尼自然响应，其指数包络（振荡幅值的外部边界）为 exp(−ζ·$\omega_n$·t)，所以常使用：

$$
\begin{gathered}
\tau=\frac{1}{\zeta\omega_n} \\
t_{s,5\%}\approx\frac{3}{\zeta\omega_n}
\end{gathered}
$$

该式只是按指数包络的估算，实际收敛时间还取决于响应的系数、零点和初始条件。临界阻尼存在 t·exp(−$\omega_n$t) 项，过阻尼存在两个不同时间常数，尤其高阻尼时不能直接套用 3/(ζ·$\omega_n$)。

对于无零点标准二阶低通系统，在 0 < ζ < 1 时，单位阶跃超调量（超过最终值的比例）可用：

$$
M_p=\exp\left(-\frac{\pi\zeta}{\sqrt{1-\zeta^2}}\right)\times100\%
$$

但自研速度通道和两者的角度通道有零点，不可直接沿用这一超调公式；临界、过阻尼也不保证带零点输出没有一次超调。

### 5.7 用文章中的 VESC 参数实际计算

取文章中示例 $K_p$ = 2000、$K_i$ = 30000（不是已确认的自研实机参数）：

$$
\begin{gathered}
\omega_n=\sqrt{30000}=173.205\,\mathrm{rad/s} \\
f_n=\frac{173.205}{2\pi}=27.566\,\mathrm{Hz} \\
\zeta=\frac{2000}{2\times173.205}=5.774
\end{gathered}
$$

ζ > 1，故属于明显过阻尼系统。

计算零极点：

$$
\begin{gathered}
s_z=-\frac{30000}{2000}=-15 \\
s_{1,2}=\frac{-2000\pm\sqrt{2000^2-4\times30000}}{2} \\
s_1=-15.114\,\mathrm{s}^{-1} \\
s_2=-1984.886\,\mathrm{s}^{-1}
\end{gathered}
$$

两个极点时间常数分别为：

$$
\begin{gathered}
\tau_1=\frac{1}{15.114}=66.16\,\mathrm{ms} \\
\tau_2=\frac{1}{1984.886}=0.504\,\mathrm{ms}
\end{gathered}
$$

慢极点对应的 5% 衰减时间约 198 ms。这也解释了为什么文章前面提到的 24 ms 不能视为该参数下速度从零到稳态的 5% 收敛时间。

值得注意的是，角度传递函数的零点 −15 与慢极点 −15.114 非常接近。虽然没有完全抵消，但会显著削弱慢极点在某些输出中的影响。因此单纯观察慢极点不能完整判断每个输出的带宽，下一章用频率响应来进一步说明。

## 6. 频率响应与带宽

### 6.1 什么是频率响应？

频率响应描述一个稳定线性系统在不同频率的正弦输入下，输出幅值和相位如何变化。

假设输入为：

$$
x(t)=A\sin(\omega t)
$$

经过系统、等待初始瞬态结束后，其输出具有相同频率，但幅值或相位可能改变：

$$
y(t)=B\sin(\omega t+\phi)
$$

幅值增益为 B/A，相位差为 φ。若 A = 1、B = 0.5、φ = −30°，说明系统输出幅值为输入的一半，并且滞后 30°。

这里的角频率 ω = 2πf 指施加给系统的扰动或测试信号的角频率，不一定是转子的实际电角速度。复数频率响应通过将 s = jω 代入传递函数获得：

$$
\begin{gathered}
H(j\omega)=\left.H(s)\right|_{s=j\omega} \\
G(\omega)=|H(j\omega)| \\
\phi(\omega)=\arg H(j\omega)
\end{gathered}
$$

Bode 图（波特图）是用对数频率坐标展示上述结果的图形，一般分为幅频图和相频图。扫频则是改变正弦输入的频率，并在各频率记录稳态幅值比和相位差，从实验上获得频率响应的方法。

### 6.2 分贝与十倍频程

分贝（dB）用于将幅值比转换为对数形式：

$$
G_{\mathrm{dB}}=20\log_{10}G
$$

为什么采用 20？功率增益的分贝定义为 10·$\log_{10}$(P_out/P_in)。对于同等阻抗条件下的信号，功率与幅值平方成正比：

$$
G_{\mathrm{dB}}=10\log_{10}(G^2)=20\log_{10}G
$$

因此：

| 幅值增益 | 分贝 |
|---:|---:|
| 1 | 0 dB |
| $\frac1{\sqrt2}\approx0.7071$ | −3.0103 dB |
| 1/2 | −6.0206 dB |
| 1/10 | −20 dB |
| 1/100 | −40 dB |

十倍频程（decade）是频率变化十倍的区间，例如 10 Hz 到 100 Hz。−20 dB/decade 表示每增加一个十倍频程，幅值增益下降到原来的 1/10；−40 dB/decade 表示下降到原来的 1/100。

### 6.3 PLL 角度通道的频率响应

之前得到两者相同的角度传递函数：

$$
H_\theta(s)=\frac{K_p s+K_i}{s^2+K_p s+K_i}
$$

将 s = jω 代入：

$$
H_\theta(j\omega)=\frac{jK_p\omega+K_i}{(j\omega)^2+jK_p\omega+K_i}
$$

因为 j² = −1，所以：

$$
H_\theta(j\omega)=\frac{K_i+jK_p\omega}{K_i-\omega^2+jK_p\omega}
$$

对于复数 a + jb，它的模为 √(a²+b²)。复数相除的模等于各自的模相除，因此得到角度幅频响应：

$$
G_\theta(\omega)=\frac{\sqrt{K_i^2+K_p^2\omega^2}}{\sqrt{(K_i-\omega^2)^2+K_p^2\omega^2}}
$$

复数的幅角可用 atan2(虚部, 实部) 计算。相除的幅角等于分子幅角减去分母幅角，因此角度相频响应为：

$$
\begin{gathered}
\phi_\theta(\omega)=\operatorname{atan2}(K_p\omega,K_i) \\
\quad -\operatorname{atan2}(K_p\omega,K_i-\omega^2)
\end{gathered}
$$

**低频情况下（ω 趋近 0）：**

$$
H_\theta(j\omega)\longrightarrow\frac{K_i}{K_i}=1
$$

幅值增益趋于 1，相位差趋于零，说明足够慢的角度变化可以被跟踪。

**高频情况下（ω 很大）：**

当 ω 足够大时，分子的 $K_p$·ω 和分母的 ω² 占主导（$K_p$ > 0）：

$$
\begin{gathered}
H_\theta(j\omega)\approx\frac{jK_p\omega}{-\omega^2} \\
=-\frac{jK_p}{\omega}
\end{gathered}
$$

幅值近似为 $K_p$/ω，相位趋于 −90°。当频率升高十倍：

$$
\begin{gathered}
\frac{G_\theta(10\omega)}{G_\theta(\omega)}\approx\frac{K_p/(10\omega)}{K_p/\omega}=\frac{1}{10} \\
20\log_{10}(1/10)=-20\,\mathrm{dB}
\end{gathered}
$$

所以该角度通道高频渐近衰减为 −20 dB/decade。

### 6.4 两种速度通道的频率响应

**VESC：输出积分状态 I**

速度到速度传递函数：

$$
H_V(s)=\frac{K_i}{s^2+K_p s+K_i}
$$

代入 s = jω：

$$
H_V(j\omega)=\frac{K_i}{K_i-\omega^2+jK_p\omega}
$$

其中分子没有 s 项，因此幅值与相位为：

$$
\begin{gathered}
G_V(\omega)=\frac{K_i}{\sqrt{(K_i-\omega^2)^2+K_p^2\omega^2}} \\
\phi_V(\omega)=-\operatorname{atan2}(K_p\omega,K_i-\omega^2)
\end{gathered}
$$

低频时 H_V(jω) 趋于 1。当频率足够高时：

$$
\begin{gathered}
H_V(j\omega)\approx-\frac{K_i}{\omega^2} \\
G_V(\omega)\approx\frac{K_i}{\omega^2}
\end{gathered}
$$

频率增加 10 倍，幅值增益变为原来的 1/100，对应 −40 dB/decade；相位趋于 −180°。

**自研 PLL：输出 P + I**

其速度到速度传递函数与角度传递函数完全相同：

$$
H_S(s)=\frac{K_p s+K_i}{s^2+K_p s+K_i}
$$

因此它的幅频和相频公式与第 6.3 节完全相同：

$$
\begin{gathered}
G_S(\omega)=G_\theta(\omega) \\
\phi_S(\omega)=\phi_\theta(\omega)
\end{gathered}
$$

高频时的衰减也是 −20 dB/decade，相位趋于 −90°。

**为什么自研速度通道衰减较慢？**

两种速度通道的分母完全相同。相除以后：

$$
\begin{gathered}
\frac{H_S(s)}{H_V(s)}=\frac{K_p s+K_i}{K_i} \\
=1+\frac{K_p}{K_i}s
\end{gathered}
$$

这个多出的因子对应一个左半平面零点 s_z = −$K_i$/$K_p$。其频率位置为：

$$
f_z=\frac{K_i}{2\pi K_p}
$$

在频率远大于 f_z 时，因子的模接近 $K_p$·ω/$K_i$，高频斜率比 VESC 增加 +20 dB/decade。因此两个极点本来贡献 −40 dB/decade，加上零点后变成 −20 dB/decade。

这就是为什么不能简单地认为“二阶 PLL 一定都是 −40 dB/decade”。

### 6.5 带宽的定义：为什么是 −3 dB？

对于直流增益为 1 的低通型系统，−3 dB 带宽是指幅值响应下降到低频增益的 1/√2（约 70.7%）时对应的频率。其平方为 0.5，因此也称半功率点。

$$
\begin{gathered}
|H(j\omega_{\mathrm{BW}})|=\frac{1}{\sqrt2} \\
f_{\mathrm{BW}}=\frac{\omega_{\mathrm{BW}}}{2\pi}
\end{gathered}
$$

一般情形下，若直流增益不是 1，分子右侧应写作 |H(0)|/√2。

这里的带宽不是硬性的最高可运行频率。超过带宽仍可能有有效输出，只是衰减与相位偏差通常更加显著。PLL 的自然频率描述特征方程的参数，带宽则是从某个具体输入输出传递函数计算得到的频率，二者不能混用。

下面分别对不带零点和带零点的传递函数求解带宽。

### 6.6 VESC 速度带宽：标准二阶低通的详细计算

从 6.4 节的速度增益出发：

$$
G_V(\omega)=\frac{K_i}{\sqrt{(K_i-\omega^2)^2+K_p^2\omega^2}}
$$

令其等于 1/√2，左右同时平方：

$$
\frac{K_i^2}{(K_i-\omega^2)^2+K_p^2\omega^2}=\frac12
$$

交叉相乘：

$$
2K_i^2=(K_i-\omega^2)^2+K_p^2\omega^2
$$

展开平方项并移项：

$$
\begin{gathered}
2K_i^2=K_i^2-2K_i\omega^2+\omega^4+K_p^2\omega^2 \\
\omega^4+(K_p^2-2K_i)\omega^2-K_i^2=0
\end{gathered}
$$

为了化简计算，令 X = ω²（因此 X ≥ 0）：

$$
X^2+(K_p^2-2K_i)X-K_i^2=0
$$

使用求根公式，选择非负的解：

$$
X=\frac{2K_i-K_p^2+\sqrt{(K_p^2-2K_i)^2+4K_i^2}}{2}
$$

取平方根即可得到 ω_BW,V = √X。

为了与文章的自然角频率及阻尼比公式对应，再将 $K_i$ = $\omega_n^2$、$K_p$ = 2ζ·$\omega_n$ 代入上述四次方程：

$$
\omega^4+(4\zeta^2-2)\omega_n^2\omega^2-\omega_n^4=0
$$

两边除以 $\omega_n^4$，并令 q = (ω/$\omega_n$)²：

$$
q^2+(4\zeta^2-2)q-1=0
$$

求正根：

$$
q=1-2\zeta^2+\sqrt{(1-2\zeta^2)^2+1}
$$

所以 VESC 速度通道的精确连续 −3 dB 带宽为：

$$
\begin{gathered}
\boxed{\omega_{\mathrm{BW},V}=\omega_n\sqrt{1-2\zeta^2+\sqrt{(1-2\zeta^2)^2+1}}} \\
f_{\mathrm{BW},V}=\frac{\omega_{\mathrm{BW},V}}{2\pi}
\end{gathered}
$$

其中 ω_BW,V 的单位是 rad/s，f_BW,V 的单位才是 Hz。

在 ζ 远大于 1 时，慢极点接近 −$K_i$/$K_p$，快极点接近 −$K_p$。在低频且远低于快极点对应角频率的范围内，分母中的 s² 可近似忽略：

$$
\begin{gathered}
H_V(s)\approx\frac{K_i}{K_p s+K_i} \\
=\frac{K_i/K_p}{s+K_i/K_p}
\end{gathered}
$$

这是一阶低通形式，因此其近似截止角频率为：

$$
\omega_{\mathrm{BW},V}\approx\frac{K_i}{K_p}=\frac{\omega_n}{2\zeta}
$$

注意：这个近似只针对不带零点且明显过阻尼的速度到速度传递函数，不是角度传递函数的带宽公式。

### 6.7 自研速度带宽及共同角度带宽：带零点的详细计算

因为自研速度与两种 PLL 的角度具有相同传递函数，所以这三者的 −3 dB 带宽计算完全一致。幅值为：

$$
G_S(\omega)=\frac{\sqrt{K_i^2+K_p^2\omega^2}}{\sqrt{(K_i-\omega^2)^2+K_p^2\omega^2}}
$$

令 G_S(ω) = 1/√2，两边平方：

$$
\frac{K_i^2+K_p^2\omega^2}{(K_i-\omega^2)^2+K_p^2\omega^2}=\frac12
$$

交叉相乘：

$$
2(K_i^2+K_p^2\omega^2)=(K_i-\omega^2)^2+K_p^2\omega^2
$$

展开移项：

$$
\begin{gathered}
2K_i^2+2K_p^2\omega^2=K_i^2-2K_i\omega^2+\omega^4+K_p^2\omega^2 \\
\omega^4-(K_p^2+2K_i)\omega^2-K_i^2=0
\end{gathered}
$$

同样令 X = ω²：

$$
X^2-(K_p^2+2K_i)X-K_i^2=0
$$

取正根：

$$
X=\frac{K_p^2+2K_i+\sqrt{(K_p^2+2K_i)^2+4K_i^2}}{2}
$$

将 $K_p$ = 2ζ·$\omega_n$、$K_i$ = $\omega_n^2$ 代入四次方程：

$$
\omega^4-(4\zeta^2+2)\omega_n^2\omega^2-\omega_n^4=0
$$

两边除以 $\omega_n^4$，并令 q = (ω/$\omega_n$)²：

$$
\begin{gathered}
q^2-(4\zeta^2+2)q-1=0 \\
q=1+2\zeta^2+\sqrt{(1+2\zeta^2)^2+1}
\end{gathered}
$$

最终得到：

$$
\begin{gathered}
\boxed{\omega_{\mathrm{BW},S}=\omega_n\sqrt{1+2\zeta^2+\sqrt{(1+2\zeta^2)^2+1}}} \\
f_{\mathrm{BW},S}=\frac{\omega_{\mathrm{BW},S}}{2\pi} \\
f_{\mathrm{BW},\theta}=f_{\mathrm{BW},S}
\end{gathered}
$$

两种带宽公式的区别来自分子是否包含 $K_p$·s。对明显过阻尼且 $K_p^2$ 远大于 $K_i$ 的情况，角度通道的末端带宽近似为 $K_p$/(2π)，这与 VESC 速度通道近似为 $K_i$/(2π$K_p$) 有很大区别。

### 6.8 将 VESC 示例参数代入，对比实际带宽

仍使用 $K_p$ = 2000、$K_i$ = 30000：

$$
\begin{gathered}
\omega_n=173.205\,\mathrm{rad/s} \\
f_n=27.566\,\mathrm{Hz} \\
\zeta=5.774
\end{gathered}
$$

| 分析对象 | −3 dB 角带宽（rad/s） | −3 dB 带宽（Hz） |
|---|---:|---:|
| VESC：角度 → 角度 | 2015.00 | 320.70 |
| 自研：角度 → 角度 | 2015.00 | 320.70 |
| VESC：速度 → 速度 | 15.11 | 2.41 |
| 自研：速度 → 速度 | 2015.00 | 320.70 |

尽管自然频率只有 27.57 Hz 且两者极点相同，VESC 的速度带宽约为 2.41 Hz，而自研速度带宽约为 320.70 Hz，相差约 133 倍。

下面给出同一组参数的数值频率响应（相位以度表示）：

| 输入扰动频率 | VESC 速度幅值（dB） | VESC 速度相位（°） | 自研速度幅值（dB） | 自研速度相位（°） |
|---:|---:|---:|---:|---:|
| 1 Hz | −0.69 | −22.75 | +0.01 | −0.03 |
| 2.405 Hz | −3.01 | −45.43 | +0.03 | −0.22 |
| 10 Hz | −12.62 | −78.29 | +0.06 | −1.71 |
| 27.566 Hz | −21.25 | −90.00 | +0.03 | −4.95 |
| 100 Hz | −32.79 | −106.19 | −0.35 | −17.55 |
| 320.697 Hz | −45.57 | −135.00 | −3.01 | −45.43 |
| 1000 Hz | −62.80 | −162.33 | −10.36 | −72.47 |

上述数值按连续传递函数计算，并非实机扫频结果。表中自研速度通道在某些频率存在轻微增益峰值，也说明即便极点均为负实数，带零点传递函数也不一定具有单调幅频响应。

这组参数中，角度零点与慢极点很接近，速度输出包含该零点时，慢极点的影响被部分抵消，因而速度输出对输入变化更敏感。VESC 仅取积分状态，完整保留了慢极点对速度响应的影响。

原文第 4.9 节（PDF 第 22 页）计算出的约 2.4 Hz 适用于 VESC 速度到速度通道，不适用于前一节带零点的角度通道。

### 6.9 输入角度噪声为何不能直接套用速度传递函数？

这里的噪声指叠加到观测器角度上的不希望出现的扰动。不再展开噪声统计，仅分析 PLL 本体的传递函数。

角度到速度的传递函数在第 4 章已经得到：

$$
\begin{gathered}
\text{VESC:}\quad H_{n,V}(s)=\frac{K_i s}{D(s)} \\
\text{自研:}\quad H_{n,S}(s)=\frac{s(K_p s+K_i)}{D(s)}
\end{gathered}
$$

当 ω 足够大时：

$$
\begin{gathered}
\text{VESC:}\quad |H_{n,V}(j\omega)|\approx\frac{K_i}{\omega}\longrightarrow0 \\
\text{自研:}\quad |H_{n,S}(j\omega)|\approx K_p
\end{gathered}
$$

这是因为自研速度中存在直接的比例校正项 P，输入角度误差的快速波动能够直接进入速度输出；VESC 的积分状态则会抑制快速变化。

仍以 $K_p$ = 2000、$K_i$ = 30000、噪声频率 1000 Hz 为例：

$$
\begin{gathered}
\omega=2\pi\times1000=6283.19\,\mathrm{rad/s} \\
|H_{n,V}(j\omega)|=6283.19\times0.0007246\approx4.55\,\mathrm{s}^{-1} \\
|H_{n,S}(j\omega)|=6283.19\times0.303525\approx1907.1\,\mathrm{s}^{-1}
\end{gathered}
$$

两个增益使用的是相同的角度输入、速度输出，因此可以直接比较。两者均为连续理想模型结果，数字实现及 SMO 本身的动态不在本例内。

| 通道 | VESC 高频衰减 | 自研 PLL 高频衰减 |
|---|---|---|
| 角度 → 角度 | −20 dB/decade | −20 dB/decade |
| 速度 → 速度 | −40 dB/decade | −20 dB/decade |
| 角度 → 速度 | −20 dB/decade | 0 dB/decade |

这组对比解释了 VESC 的积分速度和自研完整 PI 速度在平滑性、响应速度方面的本质区别。

### 6.10 相位滞后与群延迟

相位滞后描述相同频率的输出正弦波相对于输入错开了多少角度。若系统表现为纯时间延迟 τ，则：

$$
\begin{gathered}
x(t)=A\sin(\omega t) \\
y(t)=A\sin[\omega(t-\tau)] \\
=A\sin(\omega t-\omega\tau) \\
\phi=-\omega\tau=-2\pi f\tau\quad(\mathrm{rad}) \\
\phi=-360f\tau\quad(^\circ)
\end{gathered}
$$

因此固定 20 ms 纯时间延迟，在 100 Hz 下相当于两个周期，未折叠相位为 −720°，而不是把 100 Hz 直接换算成 0.1 rad/s。

群延迟 τ_g 描述相位对角频率的变化率：

$$
\tau_g(\omega)=-\frac{d\phi(\omega)}{d\omega}
$$

相位应以弧度表示。一般滤波系统的群延迟随频率变化，不能把任意频率处的群延迟直接代入 φ = −ωτ。

对于本例 VESC 速度通道，100 Hz 处的相位通过 6.4 节 atan2 公式得到 −106.19°；自研相同频率处为 −17.55°。分析 PLL 在速度控制环中引入的相位影响时，应该使用真实速度传递函数在对应频率的相位，而非仅根据自然频率或固定的收敛时间估算。

### 6.11 六章核心结论

| 对比维度 | VESC PLL | 自研 SMO + PLL |
|---|---|---|
| 鉴相方式 | 直接角度差 | 反电动势 Park 投影及归一化 |
| 连续状态方程 | 两者相同（锁定点、单位鉴相增益） | 相同 |
| 角度更新量 | P + 旧积分 | P + 新积分 |
| 对外速度输出 | I | P + I |
| 角度传递函数 | $\frac{K_p s+K_i}{D(s)}$ | 相同 |
| 速度到速度传递函数 | $\frac{K_i}{D(s)}$ | $\frac{K_p s+K_i}{D(s)}$ |
| 连续极点 | 相同 | 相同 |
| 速度到速度零点 | 无有限零点 | $-\frac{K_i}{K_p}$ |
| 自然角频率 | $\sqrt{K_i}$ | 相同 |
| 阻尼比 | $\frac{K_p}{2\sqrt{K_i}}$ | 相同 |
| 连续线性稳定条件 | $K_p>0,\ K_i>0$ | 相同 |
| 速度带宽 | 较低 | 较高（相同正增益下） |
| 速度输出特征 | 更平滑 | 响应直接，比例校正也进入速度输出 |

**最终需要记住：**共同的连续状态方程决定共同的特征方程、极点、自然角频率和阻尼比；不同的速度输出方程决定不同的传递函数分子、零点、带宽和频率响应。等效的前提是两种鉴相器在锁定附近具有近似相同的增益且不发生饱和。

若自研鉴相器局部线性增益为常数 g > 0，不等于 1，则需要将模型中的 $K_p$、$K_i$ 分别替换为 g·$K_p$、g·$K_i$，才能按相同方法分析。

---

参考：[《吃透最强开源 FOC-VESC（三_(3)）彻底搞懂电机控制中的锁相环》](https://zhuanlan.zhihu.com/p/1993080954802177981)，蛋蛋控制世界，用户提供的 PDF 第 8～23 页；以及此前提供的自研 PLL、PID 初始化及 PID 实现代码。第 4～6 章沿用原文的数学思路，重新组织表述、补充自研 PLL 的推导，并明确修正速度输入定义、零点影响及两种带宽的区别。本文只讨论连续模型，没有重新核验最新 VESC 固件或进行实机测量。
