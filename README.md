# F103_FOC
用于学习FOC相关知识 使用F103C8T6

## Clarke 变换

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

### Clarke 变换矩阵形式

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

### 逆 Clarke 变换矩阵形式

由于两个分量不能唯一还原任意三个分量，逆变换需要假设三相平衡，
即 $x_u+x_v+x_w=0$。在此条件下，按照图片采用的未归一化定义，
逆 Clarke 变换为：

$$
\begin{bmatrix}
x_u \\
x_v \\
x_w
\end{bmatrix}
=
\begin{bmatrix}
\dfrac{2}{3} & 0 \\
-\dfrac{1}{3} & \dfrac{1}{\sqrt{3}} \\
-\dfrac{1}{3} & -\dfrac{1}{\sqrt{3}}
\end{bmatrix}
\begin{bmatrix}
x_\alpha \\
x_\beta
\end{bmatrix}
$$

展开后为：

$$
\begin{aligned}
x_u &= \frac{2}{3}x_\alpha, \\
x_v &= -\frac{1}{3}x_\alpha+\frac{1}{\sqrt{3}}x_\beta, \\
x_w &= -\frac{1}{3}x_\alpha-\frac{1}{\sqrt{3}}x_\beta.
\end{aligned}
$$

图片中的 Clarke 变换是直接进行几何投影，因此没有在正变换矩阵前乘
$2/3$。部分资料会采用等幅值形式，在整个正变换矩阵前乘 $2/3$，使三相
平衡时 $x_\alpha=x_u$；此时对应的逆变换系数也会改变。实现时应保证正、
逆变换使用同一套归一化约定，不能混用。

## Park 变换

![Park 变换示意图](picture/park变换.png)

Park 变换是一种坐标变换，它将静止坐标系中的两相正交分量
$(\alpha,\beta)$，变换为随转子同步旋转坐标系中的分量 $(d,q)$。
图中 $d$ 轴与转子磁链方向重合，$q$ 轴相对 $d$ 轴逆时针超前
$90^\circ$，$\phi$ 为 $d$ 轴相对 $\alpha$ 轴的电角度。

经过 Park 变换后，原本在 $\alpha\beta$ 坐标系中随时间旋转的正弦量，
在转速与坐标系同步时会变为近似直流量。因此在 FOC 中可以分别控制：

- $d$ 轴分量：励磁（磁链）分量；
- $q$ 轴分量：转矩分量。

### Park 变换矩阵形式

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

### 逆 Park 变换矩阵形式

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

## SVPWM（空间矢量脉宽调制）

SVPWM 的目标是：在一个 PWM 周期内，通过三相逆变桥有限的开关状态，合成期望的定子电压空间矢量。它把期望矢量所在的平面划分为 6 个扇区，每个扇区宽 $60^\circ$；在每个周期内使用该扇区两侧的相邻有效矢量，再配合零矢量进行时间平均。

三相两电平逆变桥共有 $2^3=8$ 种开关状态。用 $(S_U,S_V,S_W)$ 表示 U、V、W 三相上桥臂的状态：1 表示上管导通，0 表示下管导通（实际驱动中上下管必须互补并加入死区）。其中：

- 6 个有效矢量：$V_1(100)$、$V_2(110)$、$V_3(010)$、$V_4(011)$、$V_5(001)$、$V_6(101)$；
- 2 个零矢量：$V_0(000)$ 和 $V_7(111)$，它们对应的线电压都为 0。

### 扇区判断

当前 [`svpwm()`](sensor_foc_f103/Core/Src/main.c) 接收极坐标形式的目标矢量角度 $\theta$，因此可以直接计算扇区：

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

### 相邻矢量的作用时间

设归一化后的目标矢量幅值为 $s$，当前扇区号为 $k$，一个 PWM 周期归一化为 1。当前代码计算：

$$
\begin{aligned}
t_m &= s\sin\left(k\frac{\pi}{3}-\theta\right),\\
t_n &= s\sin\left(\theta-(k-1)\frac{\pi}{3}\right),\\
t_0 &= 1-t_m-t_n.
\end{aligned}
$$

$t_m$ 和 $t_n$ 分别是扇区起始矢量 $V_k$ 与终止矢量 $V_{k+1}$ 的作用时间比例；第 6 扇区的下一个矢量循环回到 $V_1$。$t_0$ 是两个零矢量的总作用时间。工程应用中应限制 $s$ 或对作用时间限幅，确保 $t_m,t_n,t_0\ge 0$，否则已经进入过调制区。

为了得到中心对称 PWM，代码把零矢量时间平均加到三个桥臂，即每相先具有公共偏置 $t_0/2$：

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

以第 1 扇区为例，中心对称的七段式开关序列可以写成：

```text
000 -> 100 -> 110 -> 111 -> 110 -> 100 -> 000
```

对应时间依次为 $t_0/4,t_m/2,t_n/2,t_0/2,t_n/2,t_m/2,t_0/4$。这样既保持矢量合成结果不变，也使波形关于 PWM 周期中心对称，并且相邻状态通常只切换一个桥臂。

### SVPWM 大致流程

```text
d/q 电压指令
    -> 逆 Park 变换，得到 Vα、Vβ
    -> 计算或直接获得目标矢量角度与幅值
    -> 判断所在的 60° 扇区
    -> 计算相邻有效矢量作用时间 tm、tn
    -> 计算零矢量时间 t0，并检查是否过调制
    -> 按中心对称方式分配零矢量
    -> 得到 U/V/W 三相上桥臂占空比
    -> 限幅并换算成 TIM1 CCR1/CCR2/CCR3
    -> 由互补通道和死区产生六路门极信号
    -> 下一个 PWM 周期重复计算
```


## GIT提交

```Plain
<类型>(<模块>): <概要描述>（前版本号->后版本号）


【变更内容】
- 

【变更原因】
- 

【测试情况】
- 

【已知问题】
-

【影响范围】
- 

【依赖的上下层更改】
-

其中类型可以是
功能：新增驱动、新接口、算法、模块
修复：修 bug
优化：性能优化，代码风格优化，维护性优化（不影响任何上下级功能）
重构：整体结构调整，但不影响功能
文档：加注释，加readme
配置：调教参数之类的
构建：cmakelist的更新
```
