# 稳态之外（Beyond Steady State）· 知乎技术专栏归档

专注开关电源、工程磁学、并离网逆变器与 DSP 数字控制。仓库收录《稳态之外》前两个完整专栏（共 15 篇）的 Markdown 原稿、高清配图、MATLAB/Simulink R2024a 仿真模型与脚本、C 语言参考实现及 B 站配套视频脚本。

> 说明：仓库忽略了可由脚本一键重新生成的 `.mat` 仿真数据、`slprj/` 与 `.slxc` 编译缓存、打包 `.zip` 及内嵌图片离线 HTML，总体积约 30 MB。运行各篇目录下的 `.m` 脚本即可在 MATLAB/Simulink R2024a 中完整复现全部数据与图表。

---

## 第一专栏：《稳态之外：电力电子数字控制实战》（全 7 篇）

- 知乎专栏：https://www.zhihu.com/column/c_2117192155835979643

| 篇次 | 主题 | 原稿与代码 | 知乎原文 |
| :---: | :--- | :--- | :--- |
| 01 | 从电感电流看懂 S 平面与 Z 平面 | [col1/01](col1/01/article.md) | [第 01 篇](https://zhuanlan.zhihu.com/p/2116593472664884781) |
| 02 | 同一个电路，为什么不同离散化方法算出的结果不一样？ | [col1/02](col1/02/discretization_part02.md) | [第 02 篇](https://zhuanlan.zhihu.com/p/2117179800037090809) |
| 03 | 数字控制中的 1.5 拍延迟究竟从哪来？ | [col1/03](col1/03/digital_control_delay_part03.md) | [第 03 篇](https://zhuanlan.zhihu.com/p/2117196377486902427) |
| 04 | 连续 PI 控制器如何变成 DSP 代码？ | [col1/04](col1/04/digital_pi_part04.md) | [第 04 篇](https://zhuanlan.zhihu.com/p/2117206792300250554) |
| 05 | 电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快 | [col1/05](col1/05/current_loop_pi_part05_v2.md) | [第 05 篇](https://zhuanlan.zhihu.com/p/2117241665903670279) |
| 06 | 同一组 PI，为什么 Simulink 电流环可能比 DSP 少等一拍？ | [col1/06](col1/06/simulink_current_loop_part06.md) | [第 06 篇](https://zhuanlan.zhihu.com/p/2117271513460167573) |
| 07 | PI 明明能消除稳态误差，为什么单相逆变器还需要 PR 控制器？ | [col1/07](col1/07/pr_voltage_loop_part07.md) | [第 07 篇](https://zhuanlan.zhihu.com/p/2117322480201234090) |

---

## 第二专栏：《稳态之外：开关电源与变换器环路稳定性实战》（全 8 篇）

- 知乎专栏：https://www.zhihu.com/column/c_2118654098820031970

| 篇次 | 主题 | 原稿与代码 | B 站脚本 | 知乎原文 |
| :---: | :--- | :--- | :--- | :--- |
| 01 | 把电解电容换成低 ESR 陶瓷电容，为什么 Buck 反而振荡了？ | [col2/01](col2/01/buck_low_esr_oscillation_part01.md) | [脚本](col2/01/bilibili_video_script_part01.md) | [第 01 篇](https://zhuanlan.zhihu.com/p/2118654915824317623) |
| 02 | 相位裕度都有 55°，为什么加个负载还是振铃不止？ | [col2/02](col2/02/pm_vs_ms_ringing_part02.md) | [脚本](col2/02/bilibili_video_script_part02.md) | [第 02 篇](https://zhuanlan.zhihu.com/p/2118703159858276041) |
| 03 | Boost 想升高电压，为什么输出反而先下降？ | [col2/03](col2/03/boost_rhpz_part03.md) | [脚本](col2/03/bilibili_video_script_part03.md) | [第 03 篇](https://zhuanlan.zhihu.com/p/2118723473002468448) |
| 04 | 峰值电流模式占空比一过 50%，为什么会冒出大小波？ | [col2/04](col2/04/pcmc_subharmonic_part04.md) | [脚本](col2/04/bilibili_video_script_part04.md) | [第 04 篇](https://zhuanlan.zhihu.com/p/2118738568747271760) |
| 05 | 仿真 65° 相位裕度，上板为什么一加载就振？ | [col2/05](col2/05/board_phase_budget_part05.md) | [脚本](col2/05/bilibili_video_script_part05.md) | [第 05 篇](https://zhuanlan.zhihu.com/p/2118855801976656559) |
| 06 | TL431 加光耦没焊补偿电阻，零点是从哪冒出来的？ | [col2/06](col2/06/tl431_opto_loop_part06.md) | [脚本](col2/06/bilibili_video_script_part06.md) | [第 06 篇](https://zhuanlan.zhihu.com/p/2119008595245377482) |
| 07 | Buck 单机很稳，加了输入 LC 滤波器为什么会振？ | [col2/07](col2/07/input_filter_stability_part07.md) | [脚本](col2/07/bilibili_video_script_part07.md) | [第 07 篇](https://zhuanlan.zhihu.com/p/2119067056188478231) |
| 08 | 电源环路 Bode 图怎么测？注入点选错了，测出来的相位裕度可信吗？ | [col2/08](col2/08/loop_bode_measurement_part08.md) | [脚本](col2/08/bilibili_video_script_part08.md) | [第 08 篇](https://zhuanlan.zhihu.com/p/2119101025344922858) |

---

## 本地仿真复现环境

- **MATLAB / Simulink R2024a** + **Control System Toolbox**（全部 Simulink 模型均仅使用基础核心模块，零外部工具箱依赖）。
- 进入任意篇目目录后，直接运行对应的 `run_articleXX()`、`run_reviewXX()` 或 `verify_*.m` 脚本即可重建 `.slx` 模型、执行仿真并导出全部图表。
- 如需生成离线单文件 HTML 阅读版，在对应目录执行 `node compile_html_partXX.js`。
