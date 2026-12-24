# 电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快

一个电流环，给 1 A 参考阶跃，不到 0.5 ms 就稳稳进误差带，波形看着挺漂亮。

可把参考电流钉住不动，只在电感两端叠加一个 2 V 的电压扰动，电流却拖着一条长尾巴，磨了 30 ms 才慢慢爬回来。

同一组 PI 参数，面对参考变化和面对电压扰动，表现怎么会差出几十倍？

前四篇分别讲了 [S/Z 平面](https://zhuanlan.zhihu.com/p/2116593472664884781)、[离散化方法](https://zhuanlan.zhihu.com/p/2117179800037090809)、[数字控制延迟](https://zhuanlan.zhihu.com/p/2117196377486902427)和[数字 PI 代码](https://zhuanlan.zhihu.com/p/2117206792300250554)。这篇拿 RL 电流环把它们串起来，在相同交越频率下对照两种整定思路，再把电压增益换算成 DSP 里常用的调制比。

## 一、先理清电流环到底在管什么

逆变桥后的滤波电感满足

$$
L\frac{\mathrm{d}i_L}{\mathrm{d}t}=v_{inv}-v_{out}-Ri_L
$$

把输出侧电压做成前馈，令理想平均桥压指令 $v_{inv}^*=v_{out}+u$（$u$ 是 PI 输出的等效驱动电压），再把实际桥压误差、死区压降或前馈残差归成一个串联等效电压扰动 $v_d$，电感方程就变成

$$
L\frac{\mathrm{d}i_L}{\mathrm{d}t}=u_{active}+v_d-Ri_L,\qquad G_p(s)=\frac{1}{Ls+R}
$$

![图1 电流环的两条输入路径：参考电流与等效电压扰动](images/fig01_current_loop.png)

下文用 RL 平均模型分析电流内环（先不耦合外环电容、开关纹波和桥臂限幅），沿用前几篇的标称参数：

| 参数 | 数值 |
|---|---:|
| 电感 L | 2 mH |
| 串联电阻 R | 0.2 Ω |
| 控制采样周期 Ts | 50 μs（20 kHz） |
| PWM 额外装载延迟 d | 1 拍 |

电感自然极点在 $s=-R/L=-100\ \mathrm{s}^{-1}$，时间常数 $L/R=10\ \mathrm{ms}$（约 15.9 Hz）。后面那条 30 ms 的抗扰慢尾巴，根子就埋在这 10 ms 上。

## 二、先定 Kp：交越频率由相位预算定上限

第 03 篇算过，在边界采样、下一边界装载的单更新时序下，一拍装载等待加半拍 ZOH 等效滞后，合计约 $T_{d,eq}=75\ \mu\mathrm{s}$。[1]

高出 $R/(2\pi L)$ 很多时，电感对象近似为积分器，交越处相位裕度大约是

$$
PM\approx90^\circ-360 f_c T_{d,eq}
$$

若目标相位裕度留到 60° 以上，交越频率上限大约在 1110 Hz。先取 $f_c=800\ \mathrm{Hz}$，名义裕度约 68.4°。在 800 Hz 处 $2\pi f_c L\gg R$，只要 PI 零点明显低于交越频率，0 dB 处主要看电感感抗：

$$
K_p\approx2\pi f_c L=2\pi\times800\times0.002\approx10.05\ \mathrm{V/A}
$$

第一步的顺序别搞反：不是瞎拍一个 $K_p$ 再去碰运气，而是先由延迟预算定出交越频率，再用感抗算出 $K_p$。真正容易踩坑的，是接下来怎么定 $K_i$。

## 三、第一种选法：PI 零点直接抵消 RL 极点

把连续 PI 写成零极点形式：

$$
C(s)=K_p+\frac{K_i}{s}=K_p\frac{s+K_i/K_p}{s}
$$

令 $K_i/K_p=R/L$，PI 零点正好压在电感极点上，开环直接化成纯积分 $C(s)G_p(s)=K_p/(Ls)$，得出经典手算式：[2]

$$
K_p=2\pi f_c L\approx10.05\ \mathrm{V/A},\qquad K_i=2\pi f_c R\approx1005\ \mathrm{V/(A\cdot s)}
$$

放到 Z 域核对一遍。ZOH 精确离散对象为 $G_p(z)=b/(z-a)$，其中 $a=e^{-RT_s/L}\approx0.9950$、$b=(1-a)/R\approx0.0249\ \mathrm{A/V}$。[3] 后向欧拉 PI 写成

$$
C(z)=K_p+\frac{K_iT_s}{1-z^{-1}}=S\frac{z-z_0}{z-1},\qquad S=K_p+K_iT_s,\qquad z_0=\frac{K_p}{S}
$$

取 $z_0=a$ 并令交越处开环幅值等于 1：

$$
S=\frac{2\sin(\pi f_cT_s)}{b},\qquad K_p=aS\approx10.00\ \mathrm{V/A},\qquad K_i=\frac{(1-a)S}{T_s}\approx1003\ \mathrm{V/(A\cdot s)}
$$

和连续手算只差不到 0.5%——工程里电感感量随偏置掉 20% 比这点离散误差大得多，Z 域公式的主要用处是精确核对延迟、极点和裕度。加上额外装载延迟 $z^{-d}$，匹配后的开环是 $G_{ol}(z)=\frac{bS}{z-1}z^{-d}$，精确相位裕度为

$$
PM=90^\circ-(d+0.5)\cdot360 f_cT_s
$$

半拍保持已经自然含在精确离散对象里，不需要另外多串半拍延迟。

![图2 同一 RL 对象和一拍装载延迟下，三组零极点匹配 PI 的参考响应与完整闭环极点](images/fig02_reference_poles.png)

| 交越频率 | Kp（V/A） | Ki（V/(A·s)） | 相位裕度 | 参考超调 |
|---:|---:|---:|---:|---:|
| 800 Hz | 10.00 | 1003 | 68.4° | 0% |
| 1500 Hz | 18.63 | 1868 | 49.5° | 21.4% |
| 2500 Hz | 30.54 | 3061 | 22.5° | 71.0% |

800 Hz 这一组给 1 A 参考阶跃，0.45 ms 就无超调落进 ±0.02 A 误差带。光看参考跟踪，好像已经无可挑剔了。

## 四、零极点相消的盲区：慢极点只是藏起来了

现在参考不动，在电感入口直接加一个 −2 V 的持续电压扰动（模拟桥压偏差或前馈残差）。

![图3 同一组 800 Hz 零极点匹配 PI，参考快速跟踪，却留下数十毫秒的扰动恢复尾巴](images/fig03_disturbance_blindspot.png)

电流往下跌了 0.191 A，随后拖了足足 **30.1 ms** 才回到 ±10 mA 以内。

把参考传函 $G_r(z)$ 和扰动传函 $G_d(z)$ 并排写出来，原因一眼就能看穿。代入 $z_0=a$：

$$
G_r(z)=\frac{G_{ol}}{1+G_{ol}}=\frac{bS}{z^d(z-1)+bS}
$$

$$
G_d(z)=\frac{G_p(z)}{1+G_{ol}}=\frac{bz^d(z-1)}{(z-a)[z^d(z-1)+bS]}
$$

参考通道里被分子分母消掉的 $(z-a)$，在扰动传函分母里原封不动留着。那个对应时间常数 $\tau=L/R=10\ \mathrm{ms}$ 的慢极点 $z=a\approx0.995$ 从来没消失，只是参考阶跃激不活它，电压扰动一进来就把它彻底激出来了。

如果换了更低损耗的大电感，$R$ 从 0.2 Ω 降到 0.05 Ω，再按零极点相消算参数，$K_i$ 会从 1003 暴跌到 251 V/(A·s)，慢极点时间常数直接拉长到 40 ms。所以千万别拿参考阶跃响应去推断低频抗扰能力。

## 五、第二种选法：把 PI 零点放开，按相位预算来选

既然把 PI 零点锁死在 $R/L$ 上会让积分太软，干脆把积分转折频率 $f_z=K_i/(2\pi K_p)$ 独立出来调。提高 $f_z$ 能直接抬高 $K_i$、拉快抗扰恢复，代价是在交越频率处多吃掉约 $\arctan(f_z/f_c)$ 的相位：

$$
PM\approx180^\circ-\arctan\frac{2\pi f_c L}{R}-\arctan\frac{f_z}{f_c}-360 f_cT_{d,eq}
$$

为了公平对比，把交越频率锁死在 800 Hz，在 80、100、120 Hz 三档扫一下 PI 零点。后向欧拉下零点对应 $z_0=1/(1+2\pi f_z T_s)$，令 $z_c=e^{j2\pi f_cT_s}$，由交越处开环幅值等于 1 反解：

$$
S=\frac{|(z_c-1)(z_c-a)|}{b|z_c-z_0|},\qquad K_p=z_0S,\qquad K_i=\frac{(1-z_0)S}{T_s}
$$

手算初值时直接用 $K_p\approx2\pi f_c L$、$K_i=2\pi f_z K_p$，再代回精确离散模型核对完整相位裕度即可。

![图4 固定 800 Hz 交越频率，改变 PI 零点时的名义相位裕度与抗扰恢复时间](images/fig04_zero_tradeoff.png)

| PI 转折频率 fz | Kp（V/A） | Ki（V/(A·s)） | 相位裕度 | 扰动恢复至 ±10 mA |
|---:|---:|---:|---:|---:|
| 15.96 Hz（零极点匹配） | 10.00 | 1003 | 68.4° | 30.1 ms |
| 80 Hz | 9.86 | 4955 | 63.9° | 5.85 ms |
| 100 Hz | 9.80 | 6158 | 62.6° | 4.65 ms |
| 120 Hz | 9.74 | 7343 | 61.2° | 3.85 ms |

把 100 Hz 零点方案拉出来和零极点匹配同台比一下：

![图5 相同交越频率下，两种 PI 的参考阶跃、扰动响应及完整闭环极点](images/fig05_compare_designs.png)

| 指标 | 零极点匹配 | 100 Hz 零点 |
|---|---:|---:|
| 交越频率 | 800 Hz | 800 Hz |
| 相位裕度 | 68.4° | 62.6° |
| 1 A 参考超调 | 0% | 8.7% |
| 参考进入 ±0.02 A | 0.45 ms | 2.90 ms |
| −2 V 扰动最大跌落 | 0.191 A | 0.182 A |
| 扰动恢复至 ±10 mA | 30.1 ms | 4.65 ms |
| 最慢闭环极点 | 0.995 | 0.966 |

两项细节很有意思：

第一，抗扰恢复从 30.1 ms 缩短到 4.65 ms（快了约 6.5 倍），但最大跌落只从 0.191 A 缩到 0.182 A。因为扰动刚落下的头两拍，新指令还没跨过装载延迟作用到电感，电流斜率完全由 $v_d/L$ 决定，两种方案前两拍的跌落一模一样；随后的峰值偏差主要由电感、延迟和比例增益兜住，提高 $K_i$ 改善的是低频刚度和恢复尾巴，不是把瞬态跌落按同比例削平。

第二，100 Hz 方案的三个闭环极点全是正实数（没有共轭复极点），参考阶跃照样超调了 8.7%。这是因为零点位置改了，参考传函里的零点照样会推起超调。如果既要抗扰快又想压住参考超调，可以加参考前向滤波或做两自由度 PI，而不要靠退回软积分来换好看的阶跃波形。[4]

换成 50 Hz 正弦电压扰动看，匹配方案的扰动传函增益约 0.095 A/V，100 Hz 方案压到 0.047 A/V（多衰减约 6.2 dB）。

## 六、交越频率不是闭环带宽，名义裕度也不是最坏裕度

交越频率是开环过 0 dB 的位置，闭环带宽按参考传函下降到 $1/\sqrt{2}$（−3.01 dB）算。[5] 图 6 里 800 Hz 匹配方案的闭环带宽大约 1470 Hz，两个数别混用。

![图6 800 Hz 零极点匹配方案的开环增益交越与闭环带宽](images/fig06_bandwidth.png)

更实际的是参数漂移。100 Hz 方案提前花掉了近 6° 相位，电感饱和降 20%、绕组电阻变小或者装载延迟多出一拍时，裕度还够不够？固定控制器系数，把完整未相消开环扫一遍：

![图7 固定三套 PI 参数，比较参数偏差与装载延迟变化时的裕度](images/fig07_robustness.png)

| 对象或时序变化 | 800 Hz 匹配 | 800 Hz / 100 Hz | 700 Hz / 80 Hz |
|---|---:|---:|---:|
| 标称 L、R，1 拍 | 68.4° | 62.6° | 66.0° |
| L 降 20%，1 拍 | 63.2° | 58.6° | 62.6° |
| L 升 20%，1 拍 | 71.8° | 64.7° | 67.8° |
| R 降至 0.05 Ω，1 拍 | 67.6° | 61.7° | 65.0° |
| L 降 20% 且 R 降至 0.05 Ω，1 拍 | 62.3° | 57.7° | 61.6° |
| 标称 L、R，2 拍 | 54.0° | 48.2° | 53.4° |
| L 降 20% 且 R 降至 0.05 Ω，2 拍 | 44.3° | 39.8° | 45.9° |

800 Hz / 100 Hz 在标称点有 62.6°，电感降 20% 就滑到了 58.6°；把交越稍退到 700 Hz、零点取 80 Hz（$K_p=8.62\ \mathrm{V/A}$、$K_i=4332\ \mathrm{V/(A\cdot s)}$），一拍延迟下所有电感电阻角点都能稳守在 61.6° 以上。而一旦固定延迟变成两拍，三组裕度全跌破 55°。

## 七、最后一公里：把伏特增益换算成调制比

前面算出的 $K_p$、$K_i$ 都是电压量纲。如果固件里 PI 直接输出有符号调制比 $m\in[-1,1]$（按理想全桥平均模型 $v_{inv}=mV_{dc}$，具体到 HERIC 需核对调制映射），就要除掉母线电压：

$$
m^*=\frac{v_{out,ff}+u}{V_{dc}}
$$

![图8 PI 输出为伏特时，从电压指令到有符号调制比的量纲换算](images/fig08_normalization.png)

拿 400 V 恒定母线和 800 Hz / 100 Hz 方案对照一下量级：

| 物理量 | 电压型 PI | 等效调制比型 PI |
|---|---:|---:|
| Kp | 9.80 V/A | 0.0245 /A |
| Ki | 6158 V/(A·s) | 15.4 /(A·s) |
| 每拍积分系数 Ki × Ts | 0.308 V/A | 0.00077 /A |
| 输出电压前馈 | vout,ff（V） | vout,ff / 400 |

差了整整 400 倍，直接把 9.8 填进调制比 PI 必炸环路。实际母线电压会随负载和工况波动，更稳妥的做法是让 PI 保持电压量纲、在输出口除以实测母线电压；如果后级触发了调制比限幅，把残差 $\Delta u=V_{dc}(m_{sat}-m^*)$ 折回伏特送给抗积分饱和即可。

## 八、用 MATLAB 复现跟踪与抗扰对照

下面这段脚本不依赖工具箱，直接对两组 PI 跑参考阶跃（1 A）和入口电压扰动（−2 V）：

```matlab
L = 2e-3; R = 0.2; Ts = 50e-6; fc = 800;
a = exp(-R*Ts/L);
b = -expm1(-R*Ts/L)/R;
zc = exp(1j*2*pi*fc*Ts);
z0 = [a, 1/(1+2*pi*100*Ts)];
S = abs((zc-1)*(zc-a))./(b*abs(zc-z0));
Kp = z0.*S;
ki_ts = (1-z0).*S; Ki = ki_ts/Ts;

N = 2001; t = (0:N-1)*Ts;
y = zeros(N,2,2);
r = [1,0]; vd = [0,-2];

for mode = 1:2
    for j = 1:2
        x = 0; u_active = 0;
        for k = 1:N-1
            e = r(mode)-y(k,j,mode);
            x = x + ki_ts(j)*e;
            u_new = Kp(j)*e + x;
            y(k+1,j,mode) = a*y(k,j,mode) ...
                + b*(u_active + vd(mode));
            u_active = u_new;
        end
    end
end

subplot(2,1,1)
plot(t*1e3,y(:,:,1)); xlim([0 6]); grid on
ylabel('Current (A)')
legend({'Matched','100 Hz zero'})
subplot(2,1,2)
plot(t*1e3,y(:,:,2)); xlim([0 45]); grid on
ylabel('Current deviation (A)'); xlabel('Time (ms)')
legend({'Matched','100 Hz zero'})
```

关键在循环里那句 `u_active + vd(mode)`：本拍作用的是上一拍算好的控制指令，但电压扰动直接落在本拍电感上。

整套电流环整定归结起来就是：按延迟预算定交越频率和 $K_p$，拿零极点匹配作底线、再结合抗扰和相位预算抬高 $K_i$，接着拉上电感电阻漂移做双端校核，最后换算成和执行器一致的物理量纲。下一篇把这套连续电感、离散 PI、一拍装载和限幅真正搭进 Simulink 里。

---

系列：**稳态之外：电力电子数字控制实战**

- 上一篇：[04 连续 PI 控制器如何变成 DSP 代码？](https://zhuanlan.zhihu.com/p/2117206792300250554)
- 下一篇：[06 同一组 PI，为什么 Simulink 电流环可能比 DSP 少等一拍？](https://zhuanlan.zhihu.com/p/2117271513460167573)

参考资料

[1] Imperix，[Discrete control delay identification](https://imperix.com/doc/help/discrete-control-delay)。

[2] Imperix，[PI based current control](https://imperix.com/doc/implementation/pi-based-current-control)。

[3] MathWorks，[Continuous-Discrete Conversion Methods](https://www.mathworks.com/help/control/ug/continuous-discrete-conversion-methods.html)。

[4] MathWorks，[Tune PID Controller to Favor Reference Tracking or Disturbance Rejection](https://www.mathworks.com/help/control/getstart/tune-pid-controller-to-balance-tracking-and-disturbance-rejection.html)。

[5] MathWorks，[margin](https://www.mathworks.com/help/control/ref/dynamicsystem.margin.html) / [bandwidth](https://www.mathworks.com/help/control/ref/dynamicsystem.bandwidth.html)。
