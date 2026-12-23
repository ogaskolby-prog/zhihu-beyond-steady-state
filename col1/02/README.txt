稳态之外：电力电子数字控制实战 · 第 02 篇

文章：同一个电路，为什么不同离散化方法算出的结果不一样？

阅读与发布
1. 直接用浏览器打开 discretization_part02_readable.html。本文件已将 6 张图和公式图片嵌入，无需联网或 MathJax。
2. discretization_part02.md 为 LaTeX 数学标记的原稿。不要将纯文本中 $...$ 原样粘到不支持 LaTeX 的编辑器。知乎发布时，请使用支持公式和图片的导入/编辑方式，并逐段核对正式预览。
3. images/ 包含六张 250 dpi 原图，按正文顺序编排。
4. 第一篇链接：https://zhuanlan.zhihu.com/p/2116593472664884781

复现
- compare_discretization.m：基础 MATLAB 可复现六组图的核心数值与曲线，适配 R2024a 语法。Control System Toolbox 可选，仅用于最后的 c2d 极点核对。
- build_figures.py：生成发布原图。依赖 Python、NumPy、Matplotlib，以及可用中文字体；可用环境变量 CJK_FONT 指定字体文件。
- build_readable_html.py：根据 Markdown 和 images/ 生成离线 HTML。依赖 Python、Matplotlib 与 Pandoc。运行时输出同目录 HTML。

校核范围
- Python 脚本已经实际执行，核对了极点、RL 误差、LC 储能及包络、Tustin 频率映射。
- 六张图已抽查排版，HTML 中公式 SVG 与 PNG 均验证了有效的嵌入数据；当前环境没有可运行的浏览器和 MATLAB/Octave，因此未实际进行浏览器及 MATLAB 运行验证。
- 所用参数为公开文章中的模型示例，波形为数学计算结果，不是实机测量数据。
