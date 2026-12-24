# 连续 PI 控制器如何变成 DSP 代码？

前三篇依次拆了 [S/Z 平面](https://zhuanlan.zhihu.com/p/2116593472664884781)、[离散化方法](https://zhuanlan.zhihu.com/p/2117179800037090809)和[采样装载延迟](https://zhuanlan.zhihu.com/p/2117196377486902427)，这篇直接进控制器代码。

连续域里 PI 就写成一个 $K_p + K_i/s$，落到 DSP 里却多出一堆东西：积分累加、上一拍误差、输出限幅、历史状态和抗饱和分支。为什么有的代码里 $K_i$ 要乘 $T_s$、有的不乘？位置式和增量式到底差在哪儿？输出已经限幅了，电流怎么还会拖着一大段过冲？

核心就一步：把连续积分变成每一拍可执行的状态更新，并把限幅和状态管理理顺。

## 一、先把 PI 里的变量和单位对上号

以电流环为例，误差 $e(t)=i^*(t)-i(t)$，并联式 PI 输出电压指令：

$$
u(t)=K_pe(t)+K_i\int_0^t e(\tau)\,\mathrm{d}\tau+x(0)
$$

把积分支路单独记作状态 $x(t)$，更贴近代码结构：

$$
\dot{x}(t)=K_ie(t),\qquad u(t)=K_pe(t)+x(t)
$$

零初始条件下传函为 $C(s)=K_p+K_i/s$。

![图1 PI 的比例通道、积分通道与控制电压指令](images/fig01_pi_structure.png)

比例项只看当前误差，积分状态攒着历史误差。误差归零后，正是这个非零的积分状态撑住稳态输出，用来抵消电阻压降等直流需求。下文统一用电流误差进、电压指令出，各量单位如下：

| 变量 | 物理含义 | 单位 |
|---|---|---|
| e | 电流误差 | A |
| Kp | 比例增益 | V/A |
| Ki | 连续积分增益 | V/(A·s) |
| x | 积分状态（积分支路输出） | V |
| u | 控制电压指令 | V |

如果固件里直接输出归一化占空比，增益单位会跟着变，需要把母线电压、调制斜坡和标幺基准算进去，不能直接套电压域的数值。

## 二、连续积分怎么变成每拍累加？

相邻两拍之间，积分状态的增量是

$$
x[k]-x[k-1]=K_i\int_{(k-1)T_s}^{kT_s}e(t)\,\mathrm{d}t
$$

把第 02 篇讲过的三种积分法套进来：

- 前向欧拉（用上一拍误差）：$x[k]=x[k-1]+K_iT_se[k-1]$
- 后向欧拉（用当前拍误差）：$x[k]=x[k-1]+K_iT_se[k]$
- Tustin 梯形法（取两拍平均）：$x[k]=x[k-1]+\frac{K_iT_s}{2}(e[k]+e[k-1])$

三者的总输出都写成 $u[k]=K_pe[k]+x[k]$。按“先更积分、再算输出”的顺序，前向欧拉的本拍误差要到下一拍才进积分，后向欧拉和梯形法当拍就体现出来。注意这只是控制器内部的离散方式，和第 03 篇讲的 PWM 装载延迟是两码事，建模时要分开算。

![图2 同一误差序列下，三种积分方法的逐拍状态变化](images/fig02_integrator_steps.png)

拿 $T_s=50\ \mu\mathrm{s}$、$K_p=1\ \mathrm{V/A}$、$K_i=200\ \mathrm{V/(A\cdot s)}$ 算一下，提前把采样周期并进系数：

$$
g_i=K_iT_s=200\times50\times10^{-6}=0.01\ \mathrm{V/A}
$$

以后每进中断只做乘加。持续 1 A 误差下，后向欧拉每拍涨 0.01 V，200 拍（10 ms）正好涨 2 V，和连续积分严丝合缝。读别人代码时第一件事就是核对初始化里有没有预先算过 `ki_ts = Ki * Ts`，最怕把 $T_s$ 漏乘或者乘重。[1]

## 三、三种积分离散后的 Z 域传函

在零初始条件下对差分方程做 Z 变换，整理后三种线性 PI 的 Z 域传函分别为：

$$
C_F(z)=K_p+\frac{K_iT_sz^{-1}}{1-z^{-1}}
$$

$$
C_B(z)=K_p+\frac{K_iT_s}{1-z^{-1}}
$$

$$
C_T(z)=K_p+\frac{K_iT_s(1+z^{-1})}{2(1-z^{-1})}
$$

三者都保留了 $z=1$ 的积分极点，差别在于零点位置和相位特性。这些传函只描述未限幅、定参数的线性阶段；一旦加上限幅或状态复位，就不能再单靠线性传函套到底。

## 四、位置式和增量式，真的完全等价吗？

先看未限幅的后向欧拉。位置式直接维护积分状态 `integral`：

```c
integral += ki_ts * error;
u = kp * error + integral;
```

把相邻两拍位置式相减，消掉显式的 `integral`，就变成增量式：

$$
u[k]=u[k-1]+K_p(e[k]-e[k-1])+g_ie[k]
$$

```c
du = kp * (error - error_prev) + ki_ts * error;
u = u_prev + du;
error_prev = error;
u_prev = u;
```

换成前向欧拉或梯形法时，增量式里的积分项也要同步替换，比如梯形增量是 $\Delta u[k]=K_p(e[k]-e[k-1])+\frac{g_i}{2}(e[k]+e[k-1])$。

在参数不变、未限幅且初值对齐（$u[-1]=K_pe[-1]+x[-1]$）的前提下，两段代码逐拍输出一模一样。

![图3 后向欧拉位置式与增量式的输出对比及逐拍差值](images/fig03_position_incremental.png)

拿 $K_p=1$、$g_i=0.01$ 零初值手算五拍：

| 拍号 | 误差 / A | 比例项 / V | 积分状态 / V | 总输出 / V |
|---:|---:|---:|---:|---:|
| 0 | 1.0 | 1.0 | 0.010 | 1.010 |
| 1 | 1.0 | 1.0 | 0.020 | 1.020 |
| 2 | 0.5 | 0.5 | 0.025 | 0.525 |
| 3 | −0.5 | −0.5 | 0.020 | −0.480 |
| 4 | 0.0 | 0.0 | 0.020 | 0.020 |

第 4 拍误差已经归零，输出仍稳在 0.02 V；增量式虽然没声明 `integral`，历史输出 `u_prev` 里其实记着同一份状态。

但放到实际工程里，两者并不是无条件等价：只要涉及限幅、在线改增益、前馈叠加或软起动切换，状态更新规则立刻分叉。尤其在增量式里，把限幅后的 `u` 还是未限幅的 `u` 存回 `u_prev`，行为完全不同，不能因为写了增量式就默认高枕无忧、没有饱和问题。

## 五、输出已经限幅了，积分为什么还在疯涨？

电路能给电感加上的电压总有上限。如果代码只给最终输出做了截断：

```c
integral += ki_ts * error;
u_raw = kp * error + integral;
u_sat = clamp(u_raw, u_min, u_max);
```

表面看发给 PWM 的指令确实没超限，但内部 `integral` 完全不知道执行器已经顶到天花板了。只要参考电流超出电路可达范围，误差持续为正，`integral` 就会一路涨到几十伏甚至上百伏。等参考降下来、误差翻负时，积分器得花很长时间把这笔虚高的账慢慢退干净，输出一直死死贴在上限上——这就是积分饱和（windup）。

![图4 只限制 PI 输出、条件积分及反算抗饱和的状态关系](images/fig04_antiwindup_structure.png)

光给积分状态单独加一对死上下限也不够彻底，因为总输出是比例项、积分项和前馈之和，留给积分项的可用空间本来就在动态变化。

## 六、两种常用的抗饱和写法

### 条件积分（Conditional Integration）

先算出候选积分增量和候选总输出：

$$
\Delta x=g_ie[k],\qquad x_{try}=x[k-1]+\Delta x,\qquad u_{try}=K_pe[k]+x_{try}
$$

再看方向决定接不接受这一拍积分：

- 候选输出超上限且 $\Delta x>0$：本拍不积分；
- 候选输出低于下限且 $\Delta x<0$：本拍不积分；
- 其余情况正常积分（包括正在退饱和的反向误差）。

千万别粗暴写成“只要输出饱和就冻结积分”，那样误差反转时积分也动不了。拒绝本拍积分后，用旧状态重算原始输出再限幅即可。

### 反算抗饱和（Back-calculation）

先照常算候选状态和限幅输出：

$$
x_{try}=x[k-1]+g_ie[k],\qquad u_{raw}=K_pe[k]+x_{try},\qquad u_{sat}=\mathrm{clamp}(u_{raw},u_{min},u_{max})
$$

再用限幅前后的差值修正留给下一拍的积分状态：

$$
x[k]=x_{try}+K_{aw}T_s(u_{sat}-u_{raw})
$$

未饱和时 $u_{sat}=u_{raw}$，修正项自动为零；超上限时 $u_{sat}-u_{raw}<0$，反算项把积分往回拽。这里反算增益 $K_{aw}$（单位 $\mathrm{s}^{-1}$）也不能盲目往大调：在持续单边饱和且误差近似恒定时，积分状态修正步进的特征根是 $1-K_{aw}T_s$，超过离散步长允许范围反而会引发数值振荡。[2][3]

## 七、用同一组 RL 参数对比退出饱和的速度

沿用前几篇的 RL 模型（$L=2\ \mathrm{mH}$、$R=0.2\ \Omega$、$T_s=50\ \mu\mathrm{s}$、ZOH 精确对象加一拍装载延迟）。为了清楚触发饱和，把控制电压限在 ±1 V（正向稳态上限 5 A），前 40 ms 给不可达参考 8 A，40 ms 时切到 2 A。三种写法共用 $K_p=1\ \mathrm{V/A}$、$K_i=200\ \mathrm{V/(A\cdot s)}$，反算另取 $K_{aw}=500\ \mathrm{s}^{-1}$（$K_{aw}T_s=0.025$）。

![图5 同一 RL 对象、相同输出限幅，三种积分处理的闭环电流](images/fig05_windup_current.png)

前 40 ms 三条电流曲线完全重合，因为控制电压早就顶在 +1 V。到 40 ms 参考降为 2 A 时，电感电流约 4.91 A，误差立即转负。

只做输出限幅时，积分状态已经攒到了 33.9 V；哪怕比例项马上变负，总指令仍高达 31.0 V，输出继续死扛在 +1 V 长达 50.1 ms。而条件积分和反算在参考切换当拍就把指令翻成了 −1 V（功率级在下一拍装载边界收到）。

![图6 积分状态、原始输出与限幅指令的对比](images/fig06_windup_states.png)

| 方法 | 切换前积分状态 / V | 切换当拍指令 / V | 指令退出正上限耗时 |
|---|---:|---:|---:|
| 仅输出限幅 | 33.89 | +1 | 50.1 ms |
| 条件积分 | 0.00 | −1 | 0 ms |
| 反算抗饱和 | −0.90 | −1 | 0 ms |

反算切载前的积分状态是 −0.90 V，这很正常：前 40 ms 正误差撑起了很大的比例输出，反算项特意留了负积分把超额部分抵消掉，使总输出刚好压在限幅边上。

## 八、写进 DSP 的 C 代码与三个上板细节

和上面条件积分完全对应的单步 C 函数非常简洁（`ki_ts` 已乘好 $T_s$，`PIState` 跨周期持久保存）：

```c
typedef struct {
    float integral;
} PIState;

float pi_step(PIState *s, float e,
              float kp, float ki_ts,
              float umin, float umax)
{
    float di = ki_ts * e;
    float itry = s->integral + di;
    float utry = kp * e + itry;

    if ((utry > umax && di > 0.0f) ||
        (utry < umin && di < 0.0f)) {
        itry = s->integral;
    }

    s->integral = itry;
    float u = kp * e + s->integral;

    if (u > umax) return umax;
    if (u < umin) return umin;
    return u;
}
```

如果改用反算抗饱和，核心只需四行（`kaw_ts` 同样已乘好 $T_s$）：

```c
float itry = integral + ki_ts * error;
float raw = kp * error + itry;
float sat = clamp(raw, u_min, u_max);
integral = itry + kaw_ts * (sat - raw);
```

![图7 一次控制计算的顺序：计算候选值、抗饱和判定、保存状态和输出指令](images/fig07_pi_step_flow.png)

把这段代码搬到真实 DSP 上，还有三件容易踩坑的工程细节要提前看一眼：

1. **单精度浮点的数值死区**：C2000 常用的 `float` 只有约 7 位有效数字，积分小增量能不能加进去，取决于当前积分值附近的浮点最小步进（ULP）。在 256 V 附近，相邻单精度浮点数的间隔约 30.5 μV；如果每拍增量只有 10 μV，每次加法都会被直接舍回原值，造成稳态死区（而在 100 V 附近间隔约 7.6 μV，10 μV 虽不会完全消失，也会明显被量化）。遇到小误差长期积不动，先查积分状态量级和每拍增量，优先用前馈分担大直流量，或者评估补偿求和与更高精度（无硬件双精度 FPU 的老片子还要核算中断耗时）。[4]
2. **开环切闭环的无扰接管**：开环已经发着有效电压指令，切闭环时如果一把清零 `integral`，首拍指令就会猛跳。设切换瞬间想衔接的总指令为 $u_{track}$、前馈为 $u_{ff}$、当前误差 $e_0$。如果按本篇“先积分再输出”的后向欧拉顺序、且首拍未限幅，预装初值要顺手把首拍增量扣掉：[5]

$$
x_{pre}=u_{track}-u_{ff}-K_pe_0-K_iT_se_0
$$

这样首拍算出的总指令正好落在 $u_{track}$ 上。注意别把前馈已经扛走的输出电压重复塞进积分器，真机上电接管还要和同步、软起动、使能及保护状态机配合。

3. **让抗饱和看到真正生效的限幅**：如果 PI 输出的是电压指令，后面还要叠加前馈、除母线电压并做调制比限幅，就需要把后级实际限幅折算回电压量纲送回抗饱和，否则 PI 以为自己没饱和，桥臂其实早顶死了。

## 九、读数字 PI 代码的快速核对表

以后接手一份数字电源固件，顺着五个问题读就能摸清它的 PI 实现：

- `Ki` 保存的是连续增益还是已经乘过 $T_s$ 的每拍系数？
- 积分用的是本拍误差、上一拍误差，还是梯形平均？
- 位置式还是增量式？模式切换和启停时状态怎么初始化？
- 限幅后积分状态有没有继续往超限方向攒？后级调制限幅有没有回传？
- 函数算出的指令，到底是在本拍还是下一拍才真正装进 PWM 活动寄存器？

代码骨架理清了，下一篇来算最关键的参数账：给定电感、采样周期和延迟预算，$K_p$ 和 $K_i$ 究竟怎么定才既跟得快、又扛得住扰动？

---

系列：**稳态之外：电力电子数字控制实战**

- 上一篇：[03 数字控制中的 1.5 拍延迟究竟从哪来？](https://zhuanlan.zhihu.com/p/2117196377486902427)
- 下一篇：[05 电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快](https://zhuanlan.zhihu.com/p/2117241665903670279)

参考资料

[1] MathWorks，[PID Controller](https://www.mathworks.com/help/simulink/slref/pidcontroller.html)。

[2] MathWorks，[Anti-Windup Control Using PID Controller Block](https://www.mathworks.com/help/simulink/slref/anti-windup-control-using-a-pid-controller.html)。

[3] Imperix，[Discrete PI controller implementation](https://imperix.com/doc/implementation/pi-controller)。

[4] Texas Instruments，[C2000 C28x Optimization Guide: Float vs. double](https://software-dl.ti.com/C2000/docs/optimization_guide/phase1/floating_point.html)。

[5] MathWorks，[Bumpless Control Transfer Between Manual and PID Control](https://www.mathworks.com/help/simulink/slref/bumpless-control-transfer-between-manual-and-pid-control.html)。
