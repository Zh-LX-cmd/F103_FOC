# FOC Theory: Learning Reflections

基于 STM32F103C8T6 工程整理的 FOC 理论学习笔记。重点理解坐标变换和电压调制；调试经过与 Git 提交约定见 [工程开发记录](Sensored_FOC/README.md)。

## 目录

1. [前置知识 峰值与有效值](#1-前置知识-峰值与有效值)
2. [基础概念](#2-基础概念)
3. [Clarke 变换](#3-clarke-变换)
4. [Park 变换](#4-park-变换)
5. [PWM 与三相逆变桥基础](#5-pwm-与三相逆变桥基础)
6. [SPWM：正弦脉宽调制](#6-spwm正弦脉宽调制)
7. [SVPWM：空间矢量脉宽调制](#7-svpwm空间矢量脉宽调制)
8. [SPWM 与 SVPWM 的关系](#8-spwm-与-svpwm-的关系)
9. [完整 FOC 流程与单位约定](#9-完整-foc-流程与单位约定)

## 1. 前置知识 峰值与有效值

### 1.1 瞬时值与峰值

瞬时值 $x(t)$ 是某一时刻的电压或电流。对于无直流偏置的正弦波 $x(t)=X_m\sin(\omega t+\varphi)$，峰值 $X_m$ 是其最大幅度，峰峰值为 $2X_m$。后文图中的相电压圆半径 A 表示基波峰值，不是有效值。

### 1.2 有效值与 RMS

RMS 是 Root Mean Square（均方根）的缩写，即有效值。对周期信号，先将瞬时值平方，求一个周期的平均，再开平方：

$$
X_{\mathrm{rms}}=\sqrt{\frac1T\int_0^T x^2(t)\,dt}.
$$

### 1.3 正弦波峰值与有效值的换算

若 $x(t)=X_m\sin(\omega t+\varphi)$，其中 $X_m$ 为峰值，正弦平方的周期平均值为 $1/2$，因此：

$$
\boxed{X_{\mathrm{rms}}=\frac{X_m}{\sqrt2}},\qquad
U_{\mathrm{rms}}=\frac{U_m}{\sqrt2},\quad
I_{\mathrm{rms}}=\frac{I_m}{\sqrt2}.
$$

有效电压或电流表示：对同一电阻，它与相应直流电压或电流产生相同的平均发热功率。上述“峰值除以 $\sqrt2$”适用于无直流偏置的正弦波或单独的正弦基波；PWM 脉冲及含谐波波形的总有效值应按均方根定义计算。

## 2. 基础概念

### 2.1 三相电流与旋转磁场

三相绕组在空间上相差 120° 电角度，通入时间上相差 120° 的平衡正弦电流后，合成磁场会旋转。FOC 控制电流矢量相对于转子磁场的方向和大小，从而控制转矩。

本文 a/b/c 对应工程 u/v/w；αβ 是静止正交坐标系，dq 是跟随转子磁场的旋转坐标系。

### 2.2 机械角度、电角度与极对数

**机械角度** $\theta_m$ 表示转轴实际转过的角度，转轴转一圈为 $360^\circ$，即 $2\pi$ rad。编码器直接测量的是机械角度。

**电角度** $\theta_e$ 表示转子磁场在一个电周期中的位置。一个 N 极和一个 S 极组成一对磁极；极对数记为 $p$，等于磁极总数的一半，与定子槽数不是同一个概念。转轴转过一圈，磁场就经历 $p$ 个电周期。

![电角度、机械角度与极对数的关系](picture/electrical-mechanical-angle-relation.png)

例如，本工程电机为 7 极对：转轴机械转过 $1^\circ$，电角度就变化 $7^\circ$；转轴机械转过约 $51.43^\circ$，电角度已经变化 $360^\circ$。

**Park 变换和逆 Park 变换使用的是电角度**，即转子磁链方向（d 轴）相对于静止 α 轴的角度。多极对电机不能直接把编码器机械角度当作 Park 的输入，否则 dq 坐标系无法与转子磁场正确同步。传入 sin/cos 函数时还要使用弧度制。

机械零点与磁场电零点需要先校准。若方向约定一致，并以校准位置作为零点，角度关系为：

$$
\boxed{\theta_e=p\,\theta_m}
$$

若从编码器原始机械角度 $\theta_{\mathrm{enc}}$ 计算，并将校准得到的机械零偏记为 $\theta_{m0}$，则：

$$
\boxed{
\theta_e=\operatorname{wrap}_{[0,\,2\pi)}
\left[p\left(\theta_{\mathrm{enc}}-\theta_{m0}\right)\right]
}
$$

其中 wrap 表示按 $2\pi$ 回绕到一个电周期；角度单位为 rad。若机械角已减去零偏，则直接乘极对数，不要再次扣除零偏。

## 3. Clarke 变换

### 3.1 坐标轴与几何投影

![Clarke 变换示意图](picture/Clark变换.png)

Clarke 变换是一种坐标变换，它将三相静止坐标系中的分量
$(u,v,w)$，投影到两相正交静止坐标系 $(\alpha,\beta)$ 中。
图中 $\alpha$ 轴与 $u$ 轴重合，$v$ 轴和 $w$ 轴分别与 $u$ 轴相差
$120^\circ$。三相分量投影到相互垂直的 $\alpha$ 轴和 $\beta$ 轴后，
可以用两个正交分量表示原来的三相合成空间矢量。

经过 Clarke 变换后，三相交流量被转换为 $\alpha\beta$ 坐标系中的两相交流量。
在三相平衡且不含零序分量时，三相量满足：

$$
x_u+x_v+x_w=0
$$

因此只需要两个独立分量就能完整表示三相系统。Clarke 变换通常是 FOC
坐标变换的第一步，其输出会继续送入 Park 变换。

### 3.2 未归一化的变换公式

按照图片中的几何投影定义，将 $uvw$ 坐标系中的分量变换到
$\alpha\beta$ 坐标系：

$$
\begin{bmatrix}
x_\alpha \\
x_\beta
\end{bmatrix}
=
\begin{bmatrix}
1 & -\dfrac{1}{2} & -\dfrac{1}{2} \\
0 & \dfrac{\sqrt{3}}{2} & -\dfrac{\sqrt{3}}{2}
\end{bmatrix}
\begin{bmatrix}
x_u \\
x_v \\
x_w
\end{bmatrix}
$$

展开后为：

$$
\begin{aligned}
x_\alpha
&=x_u-x_v\cos60^\circ-x_w\cos60^\circ \\
&=x_u-\frac{1}{2}x_v-\frac{1}{2}x_w, \\
x_\beta
&=x_v\cos30^\circ-x_w\cos30^\circ \\
&=\frac{\sqrt{3}}{2}(x_v-x_w).
\end{aligned}
$$

其中 $x$ 可以表示电流、电压或磁链等空间矢量。图片中的
$I_u,I_v,I_w$ 代入上式后，得到的就是 $I_\alpha,I_\beta$。

在无零序分量、$x_a+x_b+x_c=0$ 时，该未归一化定义对应的逆变换为：

$$
x_a=\frac23x_\alpha,\qquad
x_b=-\frac13x_\alpha+\frac1{\sqrt3}x_\beta,\qquad
x_c=-\frac13x_\alpha-\frac1{\sqrt3}x_\beta.
$$

**未归一化与等幅值形式采用不同的正、逆变换系数，不能混用。** 工程使用下面的等幅值形式。

### 3.3 等幅值变换

#### 3.3.1 乘以 2/3 的作用

前面的几何投影形式未乘归一化系数。对于平衡正弦三相电流，其 αβ 合成幅值是单相电流峰值的 $3/2$；在正变换矩阵前乘 $2/3$，便得到等幅值 Clarke 变换。这里的“等幅值”指 αβ 电流矢量的幅值等于三相电流的单相峰值，不是指三个瞬时电流分别等于两个变换结果，也不是等有效值或等功率变换。

下面使用图片中的 $a,b,c$ 标记，分别对应前文的 $u,v,w$：

$$
\begin{bmatrix}
i_\alpha\\
i_\beta
\end{bmatrix}
=
\frac{2}{3}
\begin{bmatrix}
1&-\frac12&-\frac12\\
0&\frac{\sqrt3}{2}&-\frac{\sqrt3}{2}
\end{bmatrix}
\begin{bmatrix}
i_a\\
i_b\\
i_c
\end{bmatrix}.
$$

展开后为：

$$
\begin{aligned}
i_\alpha&=\frac{2}{3}\left(i_a-\frac12i_b-\frac12i_c\right),\\
i_\beta&=\frac{1}{\sqrt3}(i_b-i_c).
\end{aligned}
$$

#### 3.3.2 基尔霍夫定律与两相采样化简

对于中性点不引出、无额外电流通路的三相三线电机，依据**基尔霍夫电流定律**，统一取各相电流流入电机为正，有：

$$
i_a+i_b+i_c=0,\qquad i_c=-(i_a+i_b).
$$

这一电流和为零的关系并不要求瞬时电流一定是理想平衡正弦。将其代入上述正变换，逐项化简：

$$
\begin{aligned}
i_\alpha
&=\frac{2}{3}\left[i_a-\frac12i_b+\frac12(i_a+i_b)\right]
=i_a,\\
i_\beta
&=\frac{1}{\sqrt3}(i_b-i_c)
=\frac{1}{\sqrt3}(i_b+i_a+i_b)
=\frac{i_a+2i_b}{\sqrt3}.
\end{aligned}
$$

最终得到仅使用两相电流的形式：

$$
\boxed{
i_\alpha=i_a,\qquad
i_\beta=\frac{i_a+2i_b}{\sqrt3}
}
$$

![利用基尔霍夫电流定律化简为两相电流采样](picture/clarke-amplitude-invariant-two-phase.png)

工程中的 CMSIS 函数 arm_clarke_f32() 使用的就是这个两相输入公式。若三相电流为峰值 $I_m$ 的平衡正弦量，则 $\sqrt{i_\alpha^2+i_\beta^2}=I_m$；之后理想 Park 变换只旋转坐标系，也保持该合成幅值。

**通过基尔霍夫电流定律，可以用两相电流计算第三相，因此化简后的等幅值 Clarke 变换只需采集两相电流即可完成变换。这也是本工程硬件只需要两相电流采样的原因。该结论以无零序电流、两相采样有效且对应同一时刻为前提；存在中性线或额外漏电通路时，不能直接套用此化简式。**

#### 3.3.3 等幅值逆 Clarke 变换

在无零序电流的条件下，对应的等幅值逆 Clarke 变换为：

$$
\begin{aligned}
i_a&=i_\alpha,\\
i_b&=-\frac12i_\alpha+\frac{\sqrt3}{2}i_\beta,\\
i_c&=-\frac12i_\alpha-\frac{\sqrt3}{2}i_\beta.
\end{aligned}
$$

![等幅值 Clarke 正变换与逆变换](picture/clarke-amplitude-invariant-forward-inverse.png)

### 3.4 工程中的 arm_clarke_f32()

arm_clarke_f32() 已包含两相输入的等幅值公式，不需要额外乘 2/3。变换结果仍以 A 为单位；除以 MAX_CURRENT 是另一个归一化步骤，不能与 Clarke 等幅值系数混淆。

## 4. Park 变换

### 4.1 为什么交流量能变成直流量

![Park 变换示意图](picture/park变换.png)

Park 变换是一种坐标变换，它将静止坐标系中的两相正交分量
$(\alpha,\beta)$，变换为随转子同步旋转坐标系中的分量 $(d,q)$。
图中 $d$ 轴与转子磁链方向重合，$q$ 轴相对 $d$ 轴逆时针超前
$90^\circ$，$\phi$ 为 $d$ 轴相对 $\alpha$ 轴的电角度。

经过 Park 变换后，原本在 $\alpha\beta$ 坐标系中随时间旋转的正弦量，
在转速与坐标系同步时会变为近似直流量。因此在 FOC 中可以分别控制：

- $d$ 轴分量：励磁（磁链）分量；
- $q$ 轴分量：转矩分量。

### 4.2 d/q 轴与电角度

本文约定 d 轴对齐转子永磁磁链，q 轴逆时针超前 d 轴 90°。Park 使用的角度是 d 轴相对于 α 轴的电角度，方向与公式中的正负号要统一。对于常见表贴式永磁电机，基本控制中常取 d 轴电流目标为 0。

### 4.3 Park 变换公式

将 $\alpha\beta$ 坐标系中的分量变换到 $dq$ 坐标系：

$$
\begin{bmatrix}
x_d \\
x_q
\end{bmatrix}
=
\begin{bmatrix}
\cos\phi & \sin\phi \\
-\sin\phi & \cos\phi
\end{bmatrix}
\begin{bmatrix}
x_\alpha \\
x_\beta
\end{bmatrix}
$$

展开后为：

$$
\begin{aligned}
x_d &= x_\alpha\cos\phi + x_\beta\sin\phi, \\
x_q &= -x_\alpha\sin\phi + x_\beta\cos\phi.
\end{aligned}
$$

其中 $x$ 可以表示电流、电压或磁链等空间矢量。

### 4.4 逆 Park 变换公式

逆 Park 变换将 $dq$ 坐标系中的分量还原到 $\alpha\beta$ 坐标系：

$$
\begin{bmatrix}
x_\alpha \\
x_\beta
\end{bmatrix}
=
\begin{bmatrix}
\cos\phi & -\sin\phi \\
\sin\phi & \cos\phi
\end{bmatrix}
\begin{bmatrix}
x_d \\
x_q
\end{bmatrix}
$$

展开后为：

$$
\begin{aligned}
x_\alpha &= x_d\cos\phi - x_q\sin\phi, \\
x_\beta &= x_d\sin\phi + x_q\cos\phi.
\end{aligned}
$$

Park 变换矩阵是正交矩阵，所以逆变换矩阵等于 Park 变换矩阵的转置。

理想 Park 变换只旋转坐标，因此 $i_d^2+i_q^2=i_\alpha^2+i_\beta^2$。逆 Park 在控制输出端通常处理电压指令；工程若使用归一化调制量，输出仍是相应的归一化量。

## 5. PWM 与三相逆变桥基础

### 5.1 占空比如何控制平均电压

占空比 $d=T_{\mathrm{on}}/T_s$，取值 $[0,1]$。改变一个开关周期内的导通比例，可以控制平均电压；电机实际承受开关脉冲，电感使电流相对平滑。

### 5.2 桥臂电压、相电压与线电压

令母线电压为 $U_{\mathrm{dc}}$，负母线为 O、电机中性点为 N。理想平均桥臂电压与线电压为：

$$
\overline v_{aO}=d_aU_{\mathrm{dc}},\qquad
\overline v_{ab}=(d_a-d_b)U_{\mathrm{dc}}.
$$

对于对称、无中性线的星形负载，令 $\overline d=(d_a+d_b+d_c)/3$，则绕组相电压为
$\overline v_{aN}=(d_a-\overline d)U_{\mathrm{dc}}$。三种电压的参考点不同，不能混用。

### 5.3 互补输出与死区

同一桥臂上下管不能同时导通。互补驱动通常需要死区防止直通，死区也会引入电压误差。具体由定时器还是驱动芯片实现，应以硬件连接和配置为准。

## 6. SPWM：正弦脉宽调制

### 6.1 怎样产生正弦变化的电压

SPWM 就是**让 PWM 的占空比按照正弦规律变化**。例如占空比逐渐从 50% 增大到 75%，再回到 50%、减小到 25%，最后回到 50%，不断重复这个过程。

从波形上看，可以用一条正弦参考波和一条高频三角波比较：正弦参考高于三角波时输出高电平，否则输出低电平。这样每个 PWM 周期的脉冲宽度就随正弦参考变化。电机绕组收到的是开关脉冲，电感让电流相对平滑。

### 6.2 三相占空比怎么计算

三相电机需要三路相差 120° 的正弦参考，因此可以直接计算：

$$
\begin{aligned}
d_a&=0.5+0.5m\sin\theta,\\
d_b&=0.5+0.5m\sin\left(\theta-\frac{2\pi}{3}\right),\\
d_c&=0.5+0.5m\sin\left(\theta+\frac{2\pi}{3}\right).
\end{aligned}
$$

其中 $d_a,d_b,d_c$ 是占空比；$\theta$ 是正弦电压参考的角度，单位 rad；$m$ 取 0～1，用来控制占空比变化的幅度。

例如 $m=0.5$ 时，三路占空比都在 25%～75% 之间变化，只是相位不同。这里的角度决定电压参考，不能在所有控制方式中都直接用编码器机械角度代替。

### 6.3 STM32 中怎么实现

1. 配置定时器，让三路 PWM 使用相同的 PWM 频率。
2. 每次更新时，根据当前角度计算三路占空比。
3. 将占空比换算成对应的 CCR 比较值。
4. 更新角度，重复计算。

定时器负责产生高频 PWM，软件负责更新占空比，不需要在程序里逐点画出三角波。**PWM 频率决定开关快慢，正弦参考角度的变化速度决定输出电压的电频率。**

## 7. SVPWM：空间矢量脉宽调制

### 7.1 八种开关状态与空间电压矢量

SVPWM 的目标是：在一个 PWM 周期内，通过三相逆变桥有限的开关状态，合成期望的定子电压空间矢量。它把期望矢量所在的平面划分为 6 个扇区，每个扇区宽 $60^\circ$；在每个周期内使用该扇区两侧的相邻有效矢量，再配合零矢量进行时间平均。

三相两电平逆变桥共有 $2^3=8$ 种开关状态。用 $(S_U,S_V,S_W)$ 表示 U、V、W 三相上桥臂的状态：1 表示上管导通，0 表示下管导通（实际驱动中上下管必须互补并加入死区）。其中：

- 6 个有效矢量：$V_1(100)$、$V_2(110)$、$V_3(010)$、$V_4(011)$、$V_5(001)$、$V_6(101)$；
- 2 个零矢量：$V_0(000)$ 和 $V_7(111)$，它们对应的线电压都为 0。

### 7.2 六个扇区及判断方法

若已知极坐标形式的目标矢量角度 $\theta$，因此可以直接计算扇区：

$$
k=1+\left\lfloor\frac{\theta}{\pi/3}\right\rfloor,\qquad
\theta\in[0,2\pi),\quad k\in\{1,2,\ldots,6\}
$$

使用前应先把角度归一化到 $[0,2\pi)$。特别要注意，$\theta=2\pi$ 应归一化为 0，否则会得到不存在的第 7 扇区。

FOC 中逆 Park 变换通常直接给出 $V_\alpha,V_\beta$。此时也可以按照下图根据符号和大小关系判断扇区，不必调用 `atan2()`：

![笛卡尔坐标系扇区判断表](picture/笛卡尔坐标系判断扇区%20表格形式.png)

令：

$$
A=(V_\beta>0),\qquad
B=(|V_\beta|>\sqrt{3}|V_\alpha|),\qquad
C=(V_\alpha>0)
$$

把布尔值按 0/1 参与计算：

$$
K=4A+2B+C
$$

则查表可得：

| $K$ | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 扇区 | 4 | 6 | 5 | 5 | 3 | 1 | 2 | 2 |

![笛卡尔坐标系扇区判断二叉树](picture/笛卡尔坐标系判断扇区%20二叉树加最终判断结果.png)

坐标轴和扇区边界上的点需要统一规定归属；无论归到相邻哪个扇区，理论合成结果相同，但代码中的比较符号必须保持一致。

### 7.3 相邻矢量的作用时间

在等幅值电压定义下，有效矢量的幅值为 $2U_{\mathrm{dc}}/3$。设目标电压矢量幅值为 $V^{\ast}$，定义 $s=\sqrt3V^{\ast}/U_{\mathrm{dc}}$，当前扇区号为 $k$，一个 PWM 周期归一化为 1，则：

$$
\begin{aligned}
t_m &= s\sin\left(k\frac{\pi}{3}-\theta\right),\\
t_n &= s\sin\left(\theta-(k-1)\frac{\pi}{3}\right),\\
t_0 &= 1-t_m-t_n.
\end{aligned}
$$

$t_m$ 和 $t_n$ 分别是扇区起始矢量 $V_k$ 与终止矢量 $V_{k+1}$ 的作用时间比例；第 6 扇区的下一个矢量循环回到 $V_1$。$t_0$ 是两个零矢量的总作用时间。工程应用中应限制 $s$ 或对作用时间限幅，确保 $t_m,t_n,t_0\ge 0$，否则已经进入过调制区。

### 7.4 零矢量分配与七段式序列

以第 1 扇区为例，中心对称的七段式开关序列可以写成：

```text
000 -> 100 -> 110 -> 111 -> 110 -> 100 -> 000
```

对应时间依次为 $t_0/4,t_m/2,t_n/2,t_0/2,t_n/2,t_m/2,t_0/4$。这样既保持矢量合成结果不变，也使波形关于 PWM 周期中心对称，并且相邻状态通常只切换一个桥臂。

### 7.5 三相占空比计算

为了得到中心对称 PWM，将零矢量时间平均加到三个桥臂，即每相先具有公共偏置 $t_0/2$：

$$
\begin{aligned}
d_U &= t_mS_{U,k}+t_nS_{U,k+1}+\frac{t_0}{2},\\
d_V &= t_mS_{V,k}+t_nS_{V,k+1}+\frac{t_0}{2},\\
d_W &= t_mS_{W,k}+t_nS_{W,k+1}+\frac{t_0}{2}.
\end{aligned}
$$

这里 $d_U,d_V,d_W$ 就是三个上桥臂在一个 PWM 周期内的导通比例。展开后各扇区的结果如下（令 $z=t_0/2$）：

| 扇区 | 使用的有效矢量 | $d_U$ | $d_V$ | $d_W$ |
|---:|:---:|:---:|:---:|:---:|
| 1 | $V_1,V_2$ | $t_m+t_n+z$ | $t_n+z$ | $z$ |
| 2 | $V_2,V_3$ | $t_m+z$ | $t_m+t_n+z$ | $z$ |
| 3 | $V_3,V_4$ | $z$ | $t_m+t_n+z$ | $t_n+z$ |
| 4 | $V_4,V_5$ | $z$ | $t_m+z$ | $t_m+t_n+z$ |
| 5 | $V_5,V_6$ | $t_n+z$ | $z$ | $t_m+t_n+z$ |
| 6 | $V_6,V_1$ | $t_m+t_n+z$ | $z$ | $t_m+z$ |



### 7.6 线性调制范围与过调制

若希望电压矢量在所有角度保持同一幅值，理想线性范围为：

$$
\boxed{V^{\ast}\le\frac{U_{\mathrm{dc}}}{\sqrt3}}
$$

这是六边形可合成区域的内切圆半径；圆外某些角度仍可合成，但不能保证同幅值参考在所有角度都线性可用。出现 $t_m+t_n>1$ 时，零矢量时间为负，需要限幅或专门的过调制处理。

**分别限制 d/q，不等于限制合成矢量幅值。** 逐相截断占空比也可能改变输出方向和幅值；实际应给采样窗口和死区留出余量。前面的 $s$ 是矢量作用时间公式中的系数，与工程归一化 d/q 的定义不同，不能直接互换。

## 8. SPWM 与 SVPWM 的关系

![SPWM 与 SVPWM 电压幅值和电路参考点](picture/spwm-svpwm-voltage-limits.svg)

图的下半部分区分各电压的参考点，上半部分比较等幅值 αβ 平面的可用电压。以下假设理想两电平逆变器、对称星形三线电机、悬浮星点和无零序反电动势，先讨论占空比 $[0,1]$ 内的线性调制。

### 8.1 看图统一符号

| 符号 | 图中含义 | 单位 |
| --- | --- | --- |
| $U_{\mathrm{dc}}$ | 正负母线之间的电压 | V |
| $v_{aO}$ | 蓝色箭头，a 相桥臂输出相对负母线 O | V |
| $v_{NO}$ | 紫色箭头，星点 N 相对 O | V |
| $v_{aN}=v_{aO}-v_{NO}$ | 绿色箭头，A 相绕组两端的相电压 | V |
| $v_{ab}=v_{aN}-v_{bN}=v_{aO}-v_{bO}$ | 橙色箭头，a、b 两相之间的线电压 | V |
| $A$ | 上方旋转圆的半径，即平衡相电压基波峰值 | V |
| $M=A/(U_{\mathrm{dc}}/\sqrt3)$ | 用统一电压基准换算后的矢量幅值 | 无量纲 |

电压箭头从参考点指向被测点，不表示电流方向。相电压、线电压的正弦基波满足：

$$
V_{\mathrm{line,peak}}=\sqrt3 A,\qquad
V_{\mathrm{phase,rms}}=\frac A{\sqrt2},\qquad
V_{\mathrm{line,rms}}=\frac{\sqrt3 A}{\sqrt2}.
$$

其中线电压关系来自 $A\sin\theta-A\sin(\theta-2\pi/3)=\sqrt3 A\cos(\theta-\pi/3)$。峰值除以 $\sqrt2$ 只用于正弦基波，不能直接计算开关脉冲的总有效值。

### 8.2 星点电位为什么除以 3

理想对称绕组的电压方程为 $v_{xN}=Ri_x+L\,di_x/dt+e_x$。三线连接使电流和为零，平衡反电动势之和也为零，因此 $v_{aN}+v_{bN}+v_{cN}=0$。再由 $v_{xO}=v_{xN}+v_{NO}$，三相相加可得：

$$
v_{aO}+v_{bO}+v_{cO}=3v_{NO}
\quad\Rightarrow\quad
\boxed{v_{NO}=\frac{v_{aO}+v_{bO}+v_{cO}}3}.
$$

**除以 3，是因为三个桥臂电压各含有一次共同的星点电位。** 相加的是对 O 的桥臂电压，不是对 N 的绕组相电压；不对称负载等情况不能直接套用。平均值形式为 $\overline v_{NO}=U_{\mathrm{dc}}(d_a+d_b+d_c)/3$。

### 8.3 SPWM 和 SVPWM 的最大幅值怎么算

**SPWM：固定中心偏置。** 占空比为 $d_a=1/2+(A/U_{\mathrm{dc}})\sin\theta$，另两相相差 120°，平均星点为 $U_{\mathrm{dc}}/2$。正弦必须装在图示的桥臂电压窗口 $0\sim U_{\mathrm{dc}}$ 内；减去星点后，窗口就是 $-U_{\mathrm{dc}}/2\sim+U_{\mathrm{dc}}/2$，所以：

$$
\frac12+\frac A{U_{\mathrm{dc}}}\le1
\quad\Rightarrow\quad
\boxed{A_{\mathrm{SPWM,max}}=\frac{U_{\mathrm{dc}}}{2}}.
$$

这就是图中橙色虚线圆的半径。

**SVPWM 公式法：移动公共偏置，用满线电压范围。** 三相共同增加同一桥臂电压偏置时，星点随之移动，相电压及线电压不变。对三相目标 $v_x^*$，选取 $z=U_{\mathrm{dc}}/2-(v_{\max}^*+v_{\min}^*)/2$，就可将其最大、最小桥臂参考对称放在母线窗口内。可实现条件为 $v_{\max}^*-v_{\min}^*\le U_{\mathrm{dc}}$，该跨度全周期最大值为 $\sqrt3 A$，于是：

$$
\sqrt3 A\le U_{\mathrm{dc}}
\quad\Rightarrow\quad
\boxed{A_{\mathrm{SVPWM,max}}=\frac{U_{\mathrm{dc}}}{\sqrt3}}.
$$

**SVPWM 画图法：先确定六边形边长。** 状态 100 的桥臂电压为 $(U_{\mathrm{dc}},0,0)$，星点为 $U_{\mathrm{dc}}/3$，所以：

$$
(v_{aN},v_{bN},v_{cN})=
\left(\frac{2U_{\mathrm{dc}}}3,-\frac{U_{\mathrm{dc}}}3,-\frac{U_{\mathrm{dc}}}3\right),
\qquad (v_\alpha,v_\beta)=\left(\frac{2U_{\mathrm{dc}}}3,0\right).
$$

六个有效矢量相隔 60°，正六边形的外接圆半径和边长均为 $R=2U_{\mathrm{dc}}/3$。图中 CP 是 R，CH 垂直于边，夹角为 30°；最大等幅值旋转圆必须完全位于六边形内，因此其半径为：

$$
A_{\mathrm{SVPWM,max}}=CH=R\cos30^\circ
=\frac{2U_{\mathrm{dc}}}3\frac{\sqrt3}2
=\boxed{\frac{U_{\mathrm{dc}}}{\sqrt3}}.
$$

**六边形边长不是 $U_{\mathrm{dc}}$。** 若图采用未乘 $2/3$ 的投影坐标，边长可以为 $U_{\mathrm{dc}}$、内切圆为 $\sqrt3 U_{\mathrm{dc}}/2$；换回本文等幅值相电压须乘 $2/3$，仍得到 $U_{\mathrm{dc}}/\sqrt3$。

### 8.4 幅值对照和母线利用率

| 基波量 | SPWM 最大值 | SVPWM 最大值 | 12 V 母线下 SPWM / SVPWM |
| --- | --- | --- | --- |
| 相电压峰值 A | $U_{\mathrm{dc}}/2$ | $U_{\mathrm{dc}}/\sqrt3$ | 6.000 / 6.928 V |
| 相电压 RMS | $U_{\mathrm{dc}}/(2\sqrt2)$ | $U_{\mathrm{dc}}/\sqrt6$ | 4.243 / 4.899 V |
| 线电压峰值 | $\sqrt3 U_{\mathrm{dc}}/2$ | $U_{\mathrm{dc}}$ | 10.392 / 12.000 V |
| 线电压 RMS | $\sqrt3 U_{\mathrm{dc}}/(2\sqrt2)$ | $U_{\mathrm{dc}}/\sqrt2$ | 7.348 / 8.485 V |
| 归一化幅值 M | $\sqrt3/2\approx0.8660$ | $1$ | 无量纲 |

$$
\frac{A_{\mathrm{SVPWM,max}}}{A_{\mathrm{SPWM,max}}}
=\frac{U_{\mathrm{dc}}/\sqrt3}{U_{\mathrm{dc}}/2}
=\frac2{\sqrt3}\approx1.1547.
$$

同母线下，SVPWM 最大线性基波电压比普通 SPWM 高 **15.47%**。若将利用率定义为“线电压基波峰值/母线电压”，就是从 86.60% 到 100%，增加 13.40 个百分点。这里提高的是电压利用能力，不是电能转换效率，也不表示功率或转矩直接提高相同比例。

### 8.5 对应工程归一化与限幅

工程使用 $v_d=dU_{\mathrm{dc}}/\sqrt3$、$v_q=qU_{\mathrm{dc}}/\sqrt3$，所以 $M=\sqrt{d^2+q^2}$。这里 d/q 无量纲，与相下标占空比 $d_a,d_b,d_c$ 不同；**$U_{\mathrm{dc}}/\sqrt3$ 是电压基准，不是 d/q 的物理单位**。

当前最高占空比限制为 0.9，保留采样窗口后，公共矢量限幅为：

| 模式 | 全角度最高占空比 | 幅值上限 | 代码取值 |
| --- | --- | --- | --- |
| 固定中心 SPWM | $1/2+M/\sqrt3$ | $0.4\sqrt3\approx0.6928$ | 0.69 |
| 对称零矢量分配 SVPWM | $1/2+M/2$ | $0.8$ | 0.8 |

这些是当前占空比窗口下的工程限制，不是前表的理想上限；更换窗口或零矢量分配方式时需重新计算。


## 9. 完整 FOC 流程与单位约定

### 9.1 电流反馈路径

两相电流采样 → Clarke 得 $i_\alpha,i_\beta$ → 使用转子电角度执行 Park → 得 $i_d,i_q$。

### 9.2 电压输出路径

电流目标减反馈 → d/q 电流 PI → $v_d,v_q$ → 逆 Park → $v_\alpha,v_\beta$ → SPWM 或 SVPWM → 三相占空比 → 定时器和驱动桥。

位置、速度环位于电流环外侧，产生内层目标。工程若直接使用归一化调制指令，应明确它与实际电压之间的比例关系。

### 9.3 各变量的单位与角度约定

| 变量 | 含义与单位 |
| --- | --- |
| $\theta_{\mathrm{enc}},\theta_m$ | 原始或相对机械角，计算时使用 rad |
| $\theta_e$ | Park/逆 Park 使用的电角度，rad |
| $i_a,i_b,i_c,i_\alpha,i_\beta,i_d,i_q$ | 电流，A；等幅值不改变单位 |
| $v_d,v_q,v_\alpha,v_\beta$ | 理论电压指令，V；代码的归一化量需另行定义换算 |
| $m$ | SPWM 占空比变化幅度的调节系数，无量纲，取 0～1 |
| $t_m,t_n,t_0$ | 占一个 PWM 周期的矢量作用时间比例，无量纲 |
| $d_a,d_b,d_c$ | 上桥臂占空比，无量纲，范围 $[0,1]$ |

正、逆变换应保持同一坐标轴方向及归一化约定。原有课程截图保留用于对照，图片中 a/b/c 对应工程 u/v/w。
