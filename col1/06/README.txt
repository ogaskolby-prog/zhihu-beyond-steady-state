稳态之外：电力电子数字控制实战 / 第 06 篇（V2 定稿版）
同一组 PI，为什么 Simulink 电流环可能比 DSP 少等一拍？

1. 文章：simulink_current_loop_part06.md（知乎导入原稿，V2 定稿版）。
2. 浏览：simulink_current_loop_part06_readable.html（内嵌 9 张高清配图与数学公式，可离线打开）。
3. 模型：bss_part06_current_loop.slx（本地 MATLAB/Simulink R2024a 实测生成），以及两个 .m 函数：
     build_part06_current_loop
     results = verify_part06_current_loop;
   仅需基础 MATLAB 和 Simulink，无需 Control System Toolbox 或 Simscape。
   顶层展开架构：在参考与反馈入口显式布置 Ref_sample / ADC_sample（50 μs Zero-Order Hold），
   内部 Sum / Gain / Saturation 保持继承采样时间（-1），默认开启 Sample Time Colors，
   主反馈线沿画布底部外围返回。
4. 自动校验（已在本地 MATLAB/Simulink R2024a 全部通过）：
   - 编译态采样时间检查（CompiledSampleTime）：确认连续对象为 [0, 0]，控制器全部模块编译为 [50 μs, 0]。
   - 8 组工况逐拍与 1 μs 连续电流网格断言（含无延迟/一拍延迟、两组 PI 参考跟踪与电压扰动、
     仅限幅/反算抗饱和，以及第 8 组连续 50 Hz Sine Wave 参考输入测试），最大偏差 < 3.2e-13 A。
   - 注：上述为本地 Simulink 软件数值仿真复核，非实际高压逆变器硬件实测。
5. 图片：images/ 下 9 张 250 dpi PNG（含已修正 ±Umax 的图 2、真实 R2024a 仿真数据的图 5 与图 9，
   以及开启采样时间颜色后的真实 R2024a 顶层模型截图图 8）。
6. 前文链接：01—05 篇正式知乎链接均已补齐；全部表格单元格均为纯文本，兼容知乎导入。
