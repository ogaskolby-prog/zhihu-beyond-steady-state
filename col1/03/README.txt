稳态之外：电力电子数字控制实战 · 第 03 篇

文章：数字控制中的 1.5 拍延迟究竟从哪来？

阅读与发布
1. digital_control_delay_part03_readable.html 为独立离线阅读版，7 张原图与全部公式图片已内嵌，无需联网或 MathJax。
2. digital_control_delay_part03.md 为 Markdown/LaTeX 原稿。全部表格为纯文本，不依赖表格内公式渲染；正文公式仍需由知乎编辑器正确导入并预览。
3. images/ 存放七张 250 dpi 发布配图，按正文顺序编排。
4. build_figures.py 为原图生成脚本。依赖 Python、NumPy、Matplotlib 与中文字体；可通过 CJK_FONT 指定字体文件。build_readable_html.py 依赖 Python、Matplotlib、Pandoc，并在同目录生成 HTML。

复现
compare_control_delay.m 可在基础 MATLAB 中生成图2、图3、图5、图7的主要数值波形，以及图4对应时序表，并核对闭环极点、交越频率、相位裕度。不需要 Control System Toolbox。时序/原理图由 Python 绘图脚本生成。
脚本采用 R2024a 兼容语法，当前环境未实际运行 MATLAB；请在本地 MATLAB 独立复核。

校核范围
Python 已实际运行，复算 RL 精确离散对象、相位与极点；另对 50 μs、75 μs、125 μs 时间模型进行算术核对，图形已人工检查，HTML 已检查公式及 PNG 内嵌资源的有效性。未进行真实浏览器或知乎导入预览验证。
本篇数字和波形仅对应文中明确设定的平均电路与时序模型，不是实机测试结果，不可据此直接整定实际高压功率级。
