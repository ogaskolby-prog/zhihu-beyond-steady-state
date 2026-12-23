# 同一组 PI，为什么 Simulink 电流环可能比 DSP 少等一拍？

上一篇[《电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快》](https://zhuanlan.zhihu.com/p/2117241665903670279)讨论了电流环 PI 的整定取舍。现在把那组 PI 放进 Simulink，接上电感、反馈和限幅，模型已经能闭环运行。但有一个常被忽略的问题：**仿真里的控制器算完电压指令，电感是不是当拍就收到了这条指令？**

如果实际 DSP 要等到下一次 PWM 影子寄存器装载，仿真模型却让指令当拍立即生效，哪怕电感、PI 参数、采样频率全部填对，模型仍然比硬件少了 50 μs 的装载等待。

这一篇不堆复杂子系统，也暂时不搭完整的 HERIC 开关网络。我们用一个顶层展开的最小 RL 电流闭环，把采样边界、逐拍计算、装载等待、零阶保持及连续电路响应逐一对齐，并在 Simulink R2024a 中用八组自动断言核对模型。

## 一、先决定哪些东西是连续的，哪些东西是离散的

单相逆变器滤波电感的电压方程为

$$
L\frac{\mathrm{d}i_L}{\mathrm{d}t}=v_{inv}-v_{out}-Ri_L
$$

令控制器输出的电压指令为 $u$。如果平均意义下的逆变桥电压指令为 $v_{inv}^*=v_{out}+u$，输出电压前馈准确、调制增益已换算且不发生额外限幅，那么电流环看见的对象就可以写成

$$
L\frac{\mathrm{d}i_L}{\mathrm{d}t}+Ri_L=u_{act}+v_d
$$

其中 $u_{act}$ 是已经生效的控制电压，$v_d$ 是前馈残差或其他等效串联电压扰动。它不是 PI 的输入误差，也不是 ADC 的电流测量噪声。

本文沿用第 05 篇的参数：

| 参数 | 数值 |
|---|---:|
| 电感 L | 2 mH |
| 等效串联电阻 R | 0.2 Ω |
| 电流环采样周期 Ts | 50 μs |
| 采样频率 fs | 20 kHz |
| RL 时间常数 | 10 ms |

在 Simulink 中，电感和电阻用连续传递函数模块表示：

$$
G_p(s)=\frac{1}{Ls+R}=\frac{1}{0.002s+0.2}
$$

连续的 $i_L(t)$ 进入 ADC 采样模块后才成为 $i_L[k]$；同样，连续参考信号也经过显式的输入采样边界进入控制器。PI 每隔 50 μs 计算一次，PWM 指令按设定时序装载。在这一模型中，PWM 环节使用分段恒定的平均电压代表一个更新区间内的作用，不生成高频开关脉冲。

![图1 连续 RL 对象与离散控制环的连接关系：紫色模块分别表示装载等待和保持，电压扰动加到对象入口](images/fig01_model_architecture.png)

这张图最重要的不是模块数量，而是三条信号没有被混成一条：**采到的电流、算出的电压、已经生效的电压。**

## 二、别急着用 PID Controller：先把一拍计算顺序搭出来

为了和第 04 篇的 DSP 代码逐行对应，先不用封装好的 PID 模块，也不用子系统把细节藏起来，直接在顶层用 `Gain`、`Sum`、`Saturation` 和 `Unit Delay` 搭一个位置式 PI。积分采用后向欧拉，抗饱和采用反算。

每次采样时刻，先读取误差：

$$
e[k]=i_{ref}[k]-i_L[k]
$$

然后用上一拍保存的积分状态计算候选积分量和原始电压指令：

$$
x_{try}[k]=x_{old}[k]+K_iT_se[k]
$$

$$
u^*[k]=K_pe[k]+x_{try}[k]
$$

原始指令经过限幅：

$$
u_{sat}[k]=\mathrm{sat}(u^*[k])
$$

反算抗饱和根据限幅残差修正积分记忆：

$$
x_{old}[k+1]=x_{try}[k]+K_{aw}T_s(u_{sat}[k]-u^*[k])
$$

注意最后一行的下标。这里更新的是**下一次调用要使用的积分状态**，不是把已经计算好的当拍输出再算一遍。

![图2 后向欧拉位置式 PI 与反算抗饱和：内部 Unit Delay 保存积分状态，不等于 PWM 装载延迟](images/fig02_pi_block.png)

对应 DSP 代码的核心就是下面几行：

```c
float error = i_ref - i_sample;
float x_try = integral + ki_ts * error;
float raw = kp * error + x_try;
float cmd = clamp(raw, -u_max, u_max);
integral = x_try + kaw_ts * (cmd - raw);
```

这里的 `ki_ts` 和 `kaw_ts` 分别是 $K_iT_s$ 和 $K_{aw}T_s$。算出的 `cmd` 只是交给调制器的指令。

PI 内部确实有一个 `Unit Delay`，但它是在保存积分状态。不要看到这个模块就认为 PWM 装载延迟已经建好了：两个 `Unit Delay` 在不同的信号路径上，解决的是两件不同的事。

## 三、PWM 装载等待：为什么漏掉一拍 Simulink 也不会报错？

假设采样和更新节拍都是 50 μs，采用第 03 篇讨论的边界采样、下一边界装载方案。为了做对照，我们搭两种可切换的模型：

- 方案 A：本拍算出的限幅指令立即生效（$u_{act}[k]=u_{sat}[k]$）。
- 方案 B：本拍算出的限幅指令，下一拍才生效（$u_{act}[k]=u_{sat}[k-1]$）。

方案 B 在限幅输出后串联一个采样时间为 $T_s$、初值为 0 的 `Unit Delay`。图中保留 `PWM_hold` 模块，是为了明确平均电压作用于连续对象的时间区间；同采样率的保持块不会再引入额外一拍。

很多初学者搭出方案 A 时，看模型既不报错、又能跑出漂亮波形，就以为模型已经正确。这里要注意 Simulink 代数环（Algebraic Loop）的判定机制：只有当一条闭合信号回路上的**所有模块都具有直接馈通（Direct Feedthrough）**——即当前时刻输出直接依赖当前时刻输入——Simulink 才会报代数环。[1]

无论是本文的连续对象 $1/(Ls+R)$，还是第 01 篇推导过的精确离散对象 $b/(z-a)$（对应 $i[k]=ai[k-1]+bu[k-1]$），当前输入都不会直接决定同一时刻的输出，两者均无直接馈通。因此，漏掉装载延迟 `Unit Delay` 时，Simulink 完全不会发出任何警告。**Simulink 不报错，只代表数学方程组没有同拍循环依赖、能够被求解，绝不代表模型准确复现了 DSP 的执行与装载时序。**

具体到 C2000 等微控制器，必须核对 ePWM 触发 ADC 的 SOC 事件、ISR 写入比较值的时机，以及影子寄存器的装载事件；三者的相对时序才决定指令何时生效。

![图3 当拍生效与下一拍生效的时序：假定初始电压指令为零，采样时刻与装载时刻位于周期边界](images/fig03_timing.png)

现在代入第 05 篇 800 Hz 零极点匹配方案的 PI（$K_p\approx10.00\ \mathrm{V/A}$、$K_i\approx1003\ \mathrm{V/(A\cdot s)}$）。参考电流在 0 时刻从 0 跳到 1 A，电感电流初值为 0。

在第 0 拍，误差为 1 A，两种方案算出的电压指令完全一样，约为 10.052 V。差别发生在电感端：方案 A 立刻施加这条平均电压；方案 B 在 0 至 50 μs 仍然施加旧指令 0 V。到 50 μs 时，方案 A 已经采到约 0.251 A，而方案 B 的电流仍是 0 A。

| 采样时刻 | 方案 A 电流 | 方案 B 电流 |
|---|---:|---:|
| 0 μs | 0 A | 0 A |
| 50 μs | 0.251 A | 0 A |
| 100 μs | 0.438 A | 0.251 A |
| 150 μs | 0.579 A | 0.501 A |

![图4 相同 PI、不同装载时序的实际电压指令与电流采样值（两种曲线使用同一组参数）](images/fig04_delay_comparison.png)

这里出现了一个反直觉结果：方案 A 虽然提前 50 μs 起步，但进入并保持在 1 A 的 ±2% 误差带用了 0.70 ms；多等一拍的方案 B 反而只用了 0.45 ms。

原因是装载延迟不仅将指令后移，还改变了反馈相位关系和闭环极点位置。相消方案中，令 $q=b(K_p+K_iT_s)$，本例 $q\approx0.251$。无附加延迟时简化参考闭环极点为 $1-q\approx0.749$；延迟一拍时，参考闭环特征方程变为

$$
z^2-z+q=0
$$

两共轭根的模长变为 $\sqrt{q}\approx0.501$，低于无延迟时的 0.749，因此参考阶跃衰减反而更快；但同一交越频率处的相位裕度已经从 82.8° 降到了 68.4°。

所以，**少一拍延迟意味着先起步，并不保证所有瞬态指标都更短；反过来也绝不能为了“整定更快”在软件里人为加延迟。** 仿真模型的职责是忠实反映硬件时序，而不是挑选一条最好看的曲线。查模型最直接的办法，就是在 Scope 上先看电压何时生效，再看电流何时响应。

## 四、求解器步长、采样边界与继承采样时间的隐患

混合连续—离散仿真里有两个必须分开的时间尺度：

| 设置 | 本文取值 | 含义 |
|---|---|---|
| 控制采样周期 Ts | 50 μs | 参考采样、ADC 采样、PI 与装载更新间隔 |
| 固定求解器步长 h | 1 μs | 连续 RL 状态的数值积分步长 |
| Solver | ode4 | 四阶 Runge-Kutta 固定步长求解 |
| 每拍求解步数 | 50 | 一次控制更新之间有 50 个连续积分子步 |

除了求解器步长，Simulink 建模还有一个极其常见的隐蔽错误：**继承采样时间（`Sample time = -1`）导致控制器“半连续、半离散”。**

按照 MathWorks 的建模规范，不建议在 `Sum`、`Gain`、`Saturation` 等算术运算模块内部强行指定采样周期，因为那会把算法运算与采样率转换混在一起。[2] 更清晰的架构是在**控制器入口边界明确采样率**：

- 连续参考信号先经过输入采样模块 `Ref_sample`（`Zero-Order Hold`，采样时间设为 $T_s$）；
- 连续电感电流经过反馈采样模块 `ADC_sample`（`Zero-Order Hold`，采样时间设为 $T_s$）；
- 控制器内部的 `Sum`、`Gain`、`Saturation` 全部保持继承采样时间（`-1`）；
- 状态记忆模块 `I_old` 与装载延迟 `PWM_load_delay` 明确设为 $T_s$。

如果漏掉了入口处的采样边界模块，直接把连续正弦参考（`Sample time = 0`）或未采样的连续电流接入 `Error`，积分支路因为有 `Unit Delay` 仍按 50 μs 更新，**比例支路（`Error -> P -> Raw -> Limit`）却会继承连续采样时间，在每个 1 μs 求解步都实时变化**——表面上搭的是数字 PI，实际上跑成了“连续比例 + 离散积分”的混合体。搭完模型后按 `Ctrl+D` 更新，打开 **Sample Time Colors（采样时间颜色图例）** 并核对编译后的采样周期，就能一眼排除这种隐患。[2]

对于每个输入保持恒定的 50 μs 区间，连续 RL 对象的精确采样状态转移为

$$
i_L[k+1]=a i_L[k]+b(u_{act}[k]+v_d[k])
$$

$$
a=e^{-RT_s/L},\qquad b=\frac{1-a}{R}
$$

本例 $a\approx0.995012479$，$b\approx0.024937604\ \mathrm{A/V}$。这就提供了一条严格的双向复核基准：Simulink 用 1 μs 步长对连续传递函数积分，独立脚本用解析系数逐拍递推，两者在所有 50 μs 采样点上的电流应当吻合到数值容差以内。

![图5 本地 Simulink R2024a 连续电感波形（1 μs）与 ZOH 精确解析递推（50 μs）的对比及采样点实测差值](images/fig05_continuous_discrete.png)

图5由本地 Simulink R2024a 仿真数据绘制：左图中圆圈与连续折线在每拍采样点完全重合，右图实测采样点最大偏差仅约 $2.2\times10^{-13}\ \mathrm{A}$（双精度浮点舍入量级）。需要再次提醒，若改用纯离散对象 $G_d(z)=b/(z-a)$ 建模，其中已含输入保持效应，只应按硬件时序串入装载延迟 $z^{-1}$，切勿重复叠加保持半拍。

## 五、以第 05 篇理论结果为基准：回归核验与扰动注入位置

建好混合仿真模型后，不能只看一条阶跃曲线平滑就收工，而应拿上一篇已经严格推导过的两组 800 Hz 交越频率 PI 做**回归基准测试（Regression Test）**，检验拆散搭建的 Simulink 模块与第 05 篇的理论模型是否逐拍一致。

| PI 方案 | Kp（V/A） | Ki（V/(A·s)） | Simulink 实测参考超调 | 参考整定（±0.02 A） | −2 V 扰动最大跌落 | 扰动恢复（±0.01 A） |
|---|---:|---:|---:|---:|---:|---:|
| 零极点匹配 | 10.00 | 1003 | 0% | 0.45 ms | 0.191 A | 30.10 ms |
| 100 Hz 零点 | 9.80 | 6158 | 8.72% | 2.90 ms | 0.182 A | 4.65 ms |

两组参数在本地 Simulink R2024a 中分别运行“1 A 参考阶跃”与“−2 V 对象入口电压扰动”，所有采样时刻的电流、指令与积分状态相对解析递推的最大误差均小于 $2.2\times10^{-13}\ \mathrm{A}$，完整复现了上一篇的各项指标。

![图6 同一 Simulink 混合模型下的回归基准波形：参考阶跃与对象入口 −2 V 电压扰动](images/fig06_tracking_disturbance.png)

在 Simulink 中做抗扰测试时，最需要核对的是**扰动注入点的物理位置**：图1和实际模型都将 $v_d$ 加在 `PWM_hold` 之后、`RL_plant` 之前，代表直接作用在电感两端的等效电压偏差（如前馈残差或桥臂压降误差）。如果误把 −2 V 加在 PI 输出之前，甚至让它一起穿过 `PWM_load_delay` 和 `Limit`，扰动就会被模型里的控制器限幅或延迟一拍，整个实验的物理含义就已经变了。

## 六、限幅不是结束：还要检查积分状态与实际装载

再把第 04 篇的抗积分饱和实验接入同一模型做回归核对：取 $K_p=1\ \mathrm{V/A}$、$K_i=200\ \mathrm{V/(A\cdot s)}$，等效控制电压限幅设为 ±1 V（用于在小模型中清晰触发饱和，非真实高压母线限值），反算系数 $K_{aw}$ 分别取 0 和 $500\ \mathrm{s}^{-1}$。参考电流初值为不可达的 8 A，在 40 ms 时降至可达的 2 A。

![图7 仅限幅与反算抗饱和的对照；右下角放大切换时刻：控制器当拍退出正限幅，实际生效指令仍需等待下一拍](images/fig07_antiwindup.png)

| 切换时刻后的表现 | 仅限幅 | 反算抗饱和 |
|---|---:|---:|
| 40 ms 旧积分状态 | 33.890 V | −0.900 V |
| 退出正限幅的计算指令 | 50.10 ms 后 | 当拍（40.00 ms） |
| 退出正限幅的实际生效电压 | 50.15 ms 后 | 下一拍（40.05 ms） |

最后一行把第 03 篇与第 04 篇真正扣在了一起：**反算抗饱和能让控制器的计算指令在 40.00 ms 当拍立刻翻转到 −1 V，但功率对象实际收到 −1 V 仍要等到 40.05 ms 的下一次装载边界。**

在 Simulink 画布上连反算支路时，还要特别注意残差取点：反算残差必须取**同一拍限幅块 `Limit` 前后之差**（$u_{sat}[k]-u^*[k]$），绝不能从 `PWM_load_delay` 之后拉线去减当前原始输出 $u^*[k]$。否则即使控制器根本没有饱和，前后两拍指令的正常动态差值也会被误判为限幅残差，持续污染积分器状态。

## 七、在 Simulink R2024a 中搭建与八组自动断言验证

配套提供两个 MATLAB 函数，无需 Control System Toolbox 或 Simscape。将它们放到同一目录，在 MATLAB R2024a 中切换到该目录后执行：

```matlab
build_part06_current_loop
results = verify_part06_current_loop;
```

`build_part06_current_loop` 自动建立顶层展开模型 `bss_part06_current_loop.slx`，参数写入模型工作区，并默认开启采样时间颜色显示，主反馈线沿画布底部外围返回，所有内部状态与测试点一目了然。

![图8 本地 Simulink R2024a 实际生成并编译后的顶层模型截图（已开启采样时间颜色：黑色为连续信号，棕褐色为 50 μs 采样边界，绿色为 50 μs 离散控制链路，红色为 1 μs 连续电流加密记录）](images/fig08_simulink_r2024a.png)

手动搭模型或审查他人模型时，核心模块设置如下：

| 模块 | 重要设置 |
|---|---|
| Reference | Step（或连续正弦源），Sample time = 0 |
| Ref_sample / ADC_sample | Zero-Order Hold，Sample time = Ts（显式输入/反馈采样边界） |
| Error / Raw / I_try / Residual / I_next | Sum，Sample time = -1（继承），残差为限幅后减限幅前 |
| P / I_increment / AW_gain | Gain 分别为 Kp、Ki*Ts、Kaw*Ts，Sample time = -1（继承） |
| Limit | Saturation，上下限为 ±Umax，Sample time = -1（继承） |
| I_old / PWM_load_delay | Unit Delay，Sample time = Ts，初值 0 |
| Delay_or_direct | Switch；use_delay = 1 选一拍装载延迟路径，0 选直接生效 |
| PWM_hold | Zero-Order Hold，Sample time = Ts |
| RL_plant | Transfer Fcn，Numerator = 1，Denominator = [L R]（连续对象） |
| To Workspace | Timeseries；控制侧 6 路日志为 Ts，连续电流 il_dense 为 Ts/50 |

`verify_part06_current_loop` 会在临时目录复制模型副本运行，不污染原 `.slx` 文件，自动完成两类严格校验（注意：这是本地 Simulink 软件数值仿真复核，不等同于真实逆变器功率硬件测试）：

1. **编译态采样时间检查**：自动编译模型并读取所有模块的 `CompiledSampleTime`，断言 `RL_plant` 与连续参考源为连续 `[0, 0]`，而控制器内部所有保持继承设置（`-1`）的 `Sum`、`Gain`、`Saturation` 以及两个 `Unit Delay` 全部严格编译为离散 `[50 μs, 0]`。
2. **八组工况逐拍与 1 μs 密集网格断言**：覆盖无延迟/一拍延迟对照、两组 PI 参考阶跃、两组 PI 电压扰动、仅限幅/反算抗饱和，以及第 8 组连续 50 Hz 正弦参考测试。本地 R2024a 实测 8 组工况的采样点与 1 μs 连续电流相对精确解析解的最大误差在 $1.7\times10^{-16}\ \mathrm{A}$ 至 $3.2\times10^{-13}\ \mathrm{A}$ 之间，全部一次通过。

调试自己的模型时，如果波形与预期不符，先别急着改 PI 参数：第一看采样时间颜色是否全绿（有无模块意外变成黑色连续节拍），第二放大前 150 μs 核对 `u_sat` 与 `u_active` 是否相差一拍装载等待，第三检查扰动注入点与抗饱和残差取点。

## 八、接入 50 Hz 连续正弦参考：从这个模型走向单相 HERIC

验证脚本的第 8 组工况做了一个直接连接下一篇的实验：将模型入口的 `Reference` 替换为连续时间的 **1 A、50 Hz 正弦波**（`Sine Wave`，`Sample time = 0`），采用第 05 篇抗扰增强后的 800 Hz / 100 Hz PI 参数闭环运行。

依靠入口处的 `Ref_sample` 模块把关，接入连续正弦源后，整个数字控制器依然严格保持 50 μs 离散执行节拍，Simulink 采样电流与 50 μs 离散解析解的最大偏差仅为 $3.7\times10^{-14}\ \mathrm{A}$。但观察进入稳态后的跟踪误差 $e[k]=i_{ref}[k]-i_L[k]$，会看到一个关键现象：

![图9 本地 Simulink R2024a 接入 50 Hz 连续正弦参考的稳态响应与残留正弦跟踪误差](images/fig09_sine50hz_r2024a.png)

面对直流阶跃参考能够做到零稳态误差的 PI 控制器，在跟踪 50 Hz 交流参考时，稳态跟踪误差始终维持在约 **±30.7 mA**（峰值超过 3%），无法像直流那样被积分器消除为零。

走向单相离网 HERIC 逆变器时，输出侧还多了一级滤波电容与负载电流：

$$
C\frac{\mathrm{d}v_{out}}{\mathrm{d}t}=i_L-i_{load}
$$

输出电压必须高精度跟踪 50 Hz 正弦参考，同时还要处理 LC 谐振阻尼、电压外环与电流内环的配合。

下一篇收官之作将直面这个核心问题：**PI 明明能消除稳态误差，为什么单相逆变器还需要 PR 控制器？** 我们将看到如何把无穷大增益搬到 50 Hz 处，以及第 02 篇埋下的离散化伏笔为什么在 PR 谐振项上直接决定成败。

---

系列：**稳态之外：电力电子数字控制实战**

前文：

- [01 从电感电流看懂 S 平面与 Z 平面](https://zhuanlan.zhihu.com/p/2116593472664884781)
- [02 同一个电路，为什么不同离散化方法算出的结果不一样？](https://zhuanlan.zhihu.com/p/2117179800037090809)
- [03 数字控制中的 1.5 拍延迟究竟从哪来？](https://zhuanlan.zhihu.com/p/2117196377486902427)
- [04 连续 PI 控制器如何变成 DSP 代码？](https://zhuanlan.zhihu.com/p/2117206792300250554)
- [05 电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快](https://zhuanlan.zhihu.com/p/2117241665903670279)

参考资料

[1] MathWorks，[Algebraic Loop Concepts](https://www.mathworks.com/help/simulink/ug/algebraic-loops.html)，直接馈通与代数环判定机制。

[2] MathWorks，[View Sample Time Information](https://www.mathworks.com/help/simulink/ug/view-sample-time-information.html)，采样时间颜色图例与编译态采样周期检查。

[3] MathWorks，[Unit Delay](https://www.mathworks.com/help/simulink/slref/unitdelay.html)；[Zero-Order Hold](https://www.mathworks.com/help/simulink/slref/zeroorderhold.html)。

[4] MathWorks，[To Workspace](https://www.mathworks.com/help/simulink/slref/toworkspace.html)；[Fixed-Step Solvers in Simulink](https://www.mathworks.com/help/simulink/ug/fixed-step-solvers-in-simulink.html)。
