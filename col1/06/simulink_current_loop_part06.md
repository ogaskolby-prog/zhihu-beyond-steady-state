# 同一组 PI，为什么 Simulink 电流环可能比 DSP 少等一拍？

上一篇[《电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快》](https://zhuanlan.zhihu.com/p/2117241665903670279)算清了电流环的 PI 参数。把参数填进 Simulink，接上电感、反馈和限幅，仿真马上就能跑出一条光滑的阶跃曲线。

但上板前最好先查一件事：仿真里的控制器刚算完电压指令，电感是不是当拍就吃到了这条指令？如果真实 DSP 要等到下一次 PWM 影子寄存器装载，模型却让指令当拍立刻生效，哪怕电感、PI 参数、采样频率全填对了，仿真照样比硬件少等了 50 μs。

这篇不套黑盒封装，也不急着搭完整开关桥，直接在顶层用基础模块搭一个最小 RL 电流闭环，把采样边界、逐拍计算、装载等待和连续电感对齐到同一条时间轴上。

## 一、先划清连续电路和离散控制的边界

串联滤波电感在输出电压准确前馈、且串联电压扰动为 $v_d$ 时满足

$$
L\frac{\mathrm{d}i_L}{\mathrm{d}t}+Ri_L=u_{act}+v_d,\qquad G_p(s)=\frac{1}{Ls+R}=\frac{1}{0.002s+0.2}
$$

其中 $u_{act}$ 是已经装进桥臂并生效的平均电压，$v_d$ 是前馈残差或其他等效串联扰动。沿用第 05 篇参数：$L=2\ \mathrm{mH}$、$R=0.2\ \Omega$、采样周期 $T_s=50\ \mu\mathrm{s}$（20 kHz）、时间常数 10 ms。

Simulink 里电感用连续传递函数块，连续电流 $i_L(t)$ 穿过 ADC 采样块才变成离散的 $i_L[k]$，连续参考同样经过显式采样边界进控制器。PWM 环节用分段恒定平均电压表示一个更新区间的作用，先不画高频开关管。

![图1 连续 RL 对象与离散控制环的连接关系：紫色模块分别表示装载等待和保持，电压扰动加到对象入口](images/fig01_model_architecture.png)

这张框图最关键的是把三条线拆开：**采到的电流、算出的电压、实际生效的电压**，不要混成一根。

## 二、先别用封装 PID，直接把一拍计算顺序展开

为了和第 04 篇的 C 代码逐行对照，直接在顶层用 `Gain`、`Sum`、`Saturation` 和 `Unit Delay` 搭后向欧拉位置式 PI 加反算抗饱和：

$$
e[k]=i_{ref}[k]-i_L[k],\qquad x_{try}[k]=x_{old}[k]+K_iT_se[k]
$$

$$
u^*[k]=K_pe[k]+x_{try}[k],\qquad u_{sat}[k]=\mathrm{sat}(u^*[k])
$$

$$
x_{old}[k+1]=x_{try}[k]+K_{aw}T_s(u_{sat}[k]-u^*[k])
$$

最后一行更新的是留给下一拍的积分状态，不是回头重算当拍输出。

![图2 后向欧拉位置式 PI 与反算抗饱和：内部 Unit Delay 保存积分状态，不等于 PWM 装载延迟](images/fig02_pi_block.png)

对应 DSP 里的核心就是五行代码：

```c
float error = i_ref - i_sample;
float x_try = integral + ki_ts * error;
float raw = kp * error + x_try;
float cmd = clamp(raw, -u_max, u_max);
integral = x_try + kaw_ts * (cmd - raw);
```

PI 里面虽然摆了一个 `Unit Delay`，但它存的是积分记忆 `integral`，不是 PWM 装载延迟。两个 `Unit Delay` 处在完全不同的路径上，缺一个都不行。

## 三、漏掉 PWM 装载延迟，Simulink 为什么完全不报错？

在 50 μs 边界采样、下一边界装载的时序下，搭两种可切换的路径做对比：

- 方案 A：当拍限幅指令立刻作用于电感（$u_{act}[k]=u_{sat}[k]$）；
- 方案 B：限幅输出后串一个采样时间 $T_s$、初值 0 的 `Unit Delay`，下一拍才生效（$u_{act}[k]=u_{sat}[k-1]$）。

方案 B 后面留着同采样率的 `PWM_hold`（Zero-Order Hold）来标明平均电压的保持区间，它不会多出一拍延迟。

很多人搭出方案 A 后，看 Simulink 不报代数环、波形又光滑，就以为没问题。其实 Simulink 只有在闭合回路上**所有模块都具有直接馈通**（当拍输出直接依赖当拍输入）时才报代数环。[1] 无论是连续对象 $1/(Ls+R)$，还是第 01 篇的离散对象 $b/(z-a)$（$i[k]=ai[k-1]+bu[k-1]$），都不存在同拍直通，所以漏掉 `PWM_load_delay` 根本不会触发报错。Simulink 不报错，只说明方程组能解，不说明时序贴合你的 DSP。

![图3 当拍生效与下一拍生效的时序：假定初始电压指令为零，采样时刻与装载时刻位于周期边界](images/fig03_timing.png)

代入第 05 篇 800 Hz 零极点匹配参数（$K_p=10.00\ \mathrm{V/A}$、$K_i=1003\ \mathrm{V/(A\cdot s)}$），在 0 时刻给 1 A 阶跃。第 0 拍两种方案都算出 10.05 V，但方案 A 在 0～50 μs 立刻加到电感上，50 μs 时电流已经爬到 0.251 A；方案 B 头一拍还在执行旧指令 0 V，50 μs 时电流仍是 0 A。

| 采样时刻 | 方案 A 电流 | 方案 B 电流 |
|---|---:|---:|
| 0 μs | 0 A | 0 A |
| 50 μs | 0.251 A | 0 A |
| 100 μs | 0.438 A | 0.251 A |
| 150 μs | 0.579 A | 0.501 A |

![图4 相同 PI、不同装载时序的实际电压指令与电流采样值](images/fig04_delay_comparison.png)

有意思的是，先起步的方案 A 进 ±2% 误差带花了 0.70 ms，多等一拍的方案 B 反而只花了 0.45 ms。令 $q=b(K_p+K_iT_s)\approx0.251$：无额外延迟时简化闭环极点在 $1-q\approx0.749$；加一拍延迟后特征方程变成 $z^2-z+q=0$，一对共轭根的模长缩到了 $\sqrt{q}\approx0.501$，阶跃收敛更快，但相位裕度已经从 82.8° 掉到了 68.4°。所以不能单凭波形快慢猜模型对不对，调模型时直接在 Scope 里把 `u_sat` 和 `u_active` 叠着看最直观。

## 四、求解器步长、采样边界与继承采样时间的坑

混合仿真里要分清两档步长：控制周期 $T_s=50\ \mu\mathrm{s}$，连续电感用 `ode4` 固定步长 $h=1\ \mu\mathrm{s}$ 积分（每拍 50 个连续子步）。

另一个特别隐蔽的坑，是采样时间继承（`Sample time = -1`）把控制器跑成“半连续、半离散”。按照 MathWorks 的建议，不要在 `Sum`、`Gain`、`Saturation` 这些算术块里到处硬写采样周期，而应该在控制器入口把采样边界卡死：[2]

- 连续参考源经过 `Ref_sample`（Zero-Order Hold，采样时间 $T_s$）；
- 连续电流经过 `ADC_sample`（Zero-Order Hold，采样时间 $T_s$）；
- 控制器内部 `Sum`、`Gain`、`Saturation` 全留 `-1` 继承；
- 状态块 `I_old` 和装载延迟 `PWM_load_delay` 明确设成 $T_s$。

要是忘了放入口处的采样块，把连续正弦参考或连续电流直接捅进 `Error`，积分支路因为有 `Unit Delay` 还按 50 μs 跑，比例支路却会继承成连续采样，每 1 μs 都在跟着变。搭完按 `Ctrl+D` 更新，打开 **Sample Time Colors** 看一眼颜色——控制器整条支路应当全是同一种离散色，混进黑色连续线立刻就能抓出来。[2]

![图5 Simulink 连续电感波形（1 μs）与 ZOH 精确解析递推（50 μs）的对比及采样点差值](images/fig05_continuous_discrete.png)

拿 1 μs 连续积分结果和第 01 篇的 ZOH 解析系数 $a=e^{-RT_s/L}$、$b=(1-a)/R$ 在所有 50 μs 采样点上对表，两者重合到浮点舍入级（图 5）。

## 五、拿第 05 篇的两组 PI 对表，顺手查扰动注入点

模型搭完先别急着往下扩，拿第 05 篇算透的两组 800 Hz 参数（零极点匹配和 100 Hz 零点）同时跑 1 A 参考阶跃和 −2 V 电压扰动，逐项核对结果是否和理论完全吻合：

| PI 方案 | Kp（V/A） | Ki（V/(A·s)） | 参考超调 | 参考整定（±0.02 A） | −2 V 扰动最大跌落 | 扰动恢复（±0.01 A） |
|---|---:|---:|---:|---:|---:|---:|
| 零极点匹配 | 10.00 | 1003 | 0% | 0.45 ms | 0.191 A | 30.1 ms |
| 100 Hz 零点 | 9.80 | 6158 | 8.72% | 2.90 ms | 0.182 A | 4.65 ms |

![图6 同一 Simulink 混合模型下的对照波形：参考阶跃与对象入口 −2 V 电压扰动](images/fig06_tracking_disturbance.png)

做抗扰仿真时要盯紧扰动加在哪儿。图 1 把 $v_d$ 加在 `PWM_hold` 之后、`RL_plant` 之前，代表直接落在电感上的串联电压偏差。如果不小心把 −2 V 加在 PI 输出端，让它跟着穿过 `Limit` 和 `PWM_load_delay`，扰动会被控制器限幅和延迟吃掉，物理含义就全变了。

## 六、抗饱和残差不能跨过装载延迟去取

再把第 04 篇的 ±1 V 限幅饱和实验放进同一模型（$K_p=1\ \mathrm{V/A}$、$K_i=200\ \mathrm{V/(A\cdot s)}$，8 A 不可达参考在 40 ms 切到 2 A，$K_{aw}$ 取 0 和 $500\ \mathrm{s}^{-1}$）。

![图7 仅限幅与反算抗饱和的对照；右下角放大切换时刻：控制器当拍退出正限幅，实际生效指令仍需等待下一拍](images/fig07_antiwindup.png)

| 切换时刻后的表现 | 仅限幅 | 反算抗饱和 |
|---|---:|---:|
| 40 ms 旧积分状态 | 33.9 V | −0.90 V |
| 退出正限幅的计算指令 | 50.1 ms 后 | 当拍（40.00 ms） |
| 退出正限幅的实际生效电压 | 50.15 ms 后 | 下一拍（40.05 ms） |

放大 40 ms 切换点就能把第 03、04 篇扣在一起：反算让计算指令在 40.00 ms 当拍立刻翻到 −1 V，电感真正吃到 −1 V 仍要等到 40.05 ms 的下一次装载边界。

连线时还有个常见错接：反算残差必须取**同一拍限幅块 `Limit` 前后之差**（$u_{sat}[k]-u^*[k]$），绝不能从 `PWM_load_delay` 后面拉线去减当拍原始输出。否则哪怕没饱和，前后两拍指令的正常变化也会被当成残差灌进积分器。

## 七、用脚本在 Simulink R2024a 复现这套模型

配套的 `build_part06_current_loop.m` 和 `verify_part06_current_loop.m` 只用 Simulink 基础模块，在 MATLAB R2024a 切换到目录直接运行：

```matlab
build_part06_current_loop
results = verify_part06_current_loop;
```

脚本会生成顶层展开模型 `bss_part06_current_loop.slx`，自动打开采样时间颜色显示，并校核编译采样周期及上述各组工况。

![图8 Simulink R2024a 生成并编译后的顶层模型（黑色为连续信号，棕褐色为 50 μs 采样边界，绿色为 50 μs 离散控制链路，红色为 1 μs 连续电流记录）](images/fig08_simulink_r2024a.png)

如果手动搭模型，关键模块配置对照下表：

| 模块 | 关键设置 |
|---|---|
| Reference | Step 或连续正弦源，Sample time = 0 |
| Ref_sample / ADC_sample | Zero-Order Hold，Sample time = Ts |
| Error / Raw / I_try / Residual / I_next | Sum，Sample time = -1（继承），残差为限幅后减限幅前 |
| P / I_increment / AW_gain | Gain，分别为 Kp、Ki*Ts、Kaw*Ts，Sample time = -1 |
| Limit | Saturation，上下限 ±Umax，Sample time = -1 |
| I_old / PWM_load_delay | Unit Delay，Sample time = Ts，初值 0 |
| Delay_or_direct | Switch，1 选一拍装载延迟，0 选直接生效 |
| PWM_hold | Zero-Order Hold，Sample time = Ts |
| RL_plant | Transfer Fcn，Numerator = 1，Denominator = [L R] |

自己调仿真发现波形不对时，按三步查最快：一看采样时间颜色里有没有混进黑色连续线，二把前 150 μs 放大对照 `u_sat` 和 `u_active` 是不是错开一拍，三查扰动注入点和抗饱和残差取点。

## 八、换上 50 Hz 正弦参考，看看 PI 留下的尾巴

最后把入口的 `Reference` 换成 1 A、50 Hz 连续正弦波，用 800 Hz / 100 Hz 那组抗扰加强后的 PI 跑进稳态。

![图9 Simulink 接入 50 Hz 连续正弦参考的稳态响应与残留跟踪误差](images/fig09_sine50hz_r2024a.png)

面对直流阶跃零静差的 PI，跟起 50 Hz 正弦电流时，稳态误差一直晃在 ±30.7 mA（峰值超过 3%），怎么也消不掉。走向单相离网逆变器时，后面还多了一级输出滤波电容 $C\frac{\mathrm{d}v_{out}}{\mathrm{d}t}=i_L-i_{load}$，电压外环要高精度跟住 230 V / 50 Hz 正弦，还要管好 LC 谐振阻尼。

下一篇就来解决这件事：PI 为什么消不掉交流稳态误差，以及单相离网逆变器怎么用准 PR 控制器把 50 Hz 误差压下去。

---

系列：**稳态之外：电力电子数字控制实战**

- 上一篇：[05 电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快](https://zhuanlan.zhihu.com/p/2117241665903670279)
- 下一篇：[07 PI 明明能消除稳态误差，为什么单相逆变器还需要 PR 控制器？](https://www.zhihu.com/column/c_2117192155835979643)

参考资料

[1] MathWorks，[Algebraic Loop Concepts](https://www.mathworks.com/help/simulink/ug/algebraic-loops.html)。

[2] MathWorks，[View Sample Time Information](https://www.mathworks.com/help/simulink/ug/view-sample-time-information.html)。

[3] MathWorks，[Unit Delay](https://www.mathworks.com/help/simulink/slref/unitdelay.html) / [Zero-Order Hold](https://www.mathworks.com/help/simulink/slref/zeroorderhold.html)。

[4] MathWorks，[Fixed-Step Solvers in Simulink](https://www.mathworks.com/help/simulink/ug/fixed-step-solvers-in-simulink.html)。
