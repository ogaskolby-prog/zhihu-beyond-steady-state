稳态之外：电力电子数字控制实战 · 第 04 篇

文章：连续 PI 控制器如何变成 DSP 代码？

阅读与发布
1. digital_pi_part04_readable.html 为独立离线阅读版，7 张图与数学公式均已内嵌，无需联网或 MathJax。
2. digital_pi_part04.md 为 Markdown/LaTeX 原稿。表格全部为纯文本；正文公式仍需在知乎编辑器中导入并预览。
3. images/ 存放七张 250 dpi 配图，按正文顺序排列。
4. build_figures.py 为原图生成脚本，依赖 Python、NumPy、Matplotlib 与中文字体，可通过 CJK_FONT 指定字体文件。
   build_readable_html.py 依赖 Python、Matplotlib、Pandoc，在同目录生成 HTML。

复现
- compare_digital_pi.m：基础 MATLAB 可复现图2、图3、图5、图6及表格数据，无需 Control System Toolbox。
- pi_step.c：独立的 C99 位置式 PI（仅限幅、条件积分、反算）及宿主机自测。
  编译测试：cc -std=c99 -O2 -Wall -Wextra -Werror -DPI_SELF_TEST pi_step.c -lm -o pi_test
  执行：./pi_test
  这里的 C 函数是假设输入有限、参数有效、状态已初始化的算法示例，不是可直接烧录的逆变器固件。
  配图采用 Python 双精度运算，C 自测采用 float 单精度运算，浮点误差容限已区分。

校核
Python 已实际执行，核对三种积分及位置式、增量式等价性，和三种积分处理的 RL 闭环结果。
C99 源码已在当前环境编译（-Wall -Wextra -Werror）并运行自测，通过全部断言。
MATLAB 脚本采用 R2024a 兼容语法，未在当前环境实际运行；需要本地独立验证。
七张图已检查，HTML 公式/图片内嵌有效；未进行真实浏览器或知乎导入验证。
参数及波形为明确假设下的数学模型结果，不是实测数据，不可直接用于高压功率级整定。
