稳态之外：电力电子数字控制实战 / 第 07 篇（V2 定稿）
PI 明明能消除稳态误差，为什么单相逆变器还需要 PR 控制器？

1. 文章原稿：pr_voltage_loop_part07.md
2. 离线阅读版：pr_voltage_loop_part07_readable.html
   内嵌 10 张高清配图（含真实 Simulink R2024a 采样时间颜色截图）与公式，无需网络；表格采用纯文本。
3. MATLAB 数值计算与全量断言（已在 MATLAB R2024a 实测通过，无需 Control System Toolbox）：
     results = verify_pr_voltage_loop;
   完成 PI / 准 PR / 理想 PR 正弦跟踪、有/无负载电流前馈（ff=1/0）多交越点裕度分析、
   闭环输出阻抗（空载源模型与 4 kW 增量响应）、format short 四位小数频偏、108 组参数极点检查、
   装载延迟扫描及 405 ms 峰值切载前 200 μs 逐拍时间线校核。
4. Simulink 顶层模型与双模式逐拍验证（已在 MATLAB/Simulink R2024a 实测通过）：
     build_part07_pr_voltage_loop
     maxError = verify_part07_simulink;
   配套包含已生成并核验通过的 bss_part07_pr_voltage_loop.slx。
   物理对象 LC_plant 直接输出 [i_L; v_o; i_load] 三路传感器信号，控制器内部不预置负载电阻，
   通过 ff_en（1 或 0）投切负载电流前馈。verify_part07_simulink 自动核验 CompiledSampleTime
   及 ff_en=1、ff_en=0 两种模式下 8 路采样信号相对解析递推的误差（实测均小于 1.2e-10）。
5. C99 线性谐振支路：pr_step.c，仅演示单精度直接二阶节递推与历史量移位顺序，
   不含逆变器保护、抗饱和或调制固件，不可直接烧录功率硬件。
   自测（已在本地 MinGW64 GCC 实测零警告通过）：
     gcc -std=c99 -Wall -Wextra -Werror -DPR_SELFTEST pr_step.c -lm -o pr_test
     ./pr_test
6. Python 对照与制图脚本：pr_reference.py、build_figures.py、build_readable_html.py，
   以及本地实测输出日志 numerical_checks.txt、c_test.txt。
7. 首尾已补齐第 01—06 篇正式知乎链接。模型为阐明控制规律的 LC 平均电压源模型，
   不等同于具体 HERIC 样机开关波形或高压硬件保护验证。
