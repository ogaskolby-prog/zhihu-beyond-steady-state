《稳态之外：电力电子数字控制实战》第 05 篇 · V2 重构版
电流环的 PI 参数到底怎么算？——跟踪快，不代表抗扰快

建议用新版整体替换原第 5 篇，不宜只插入新图。
旧版与 V2 文件名独立，方便审稿和回溯。

文件：
- current_loop_pi_part05_v2.md：知乎正文，与 images/ 相对路径对应。
- current_loop_pi_part05_v2_readable.html：独立离线阅读版，公式、图片内嵌。
- images/：8 张原创 PNG（250 dpi）。
- design_current_loop_pi_v2.m：基础 MATLAB 脚本（无需 Control System Toolbox）。精确交越设计、两种输入路径实验、零点扫描、扰动恢复和参考整定指标、闭环极点、带宽、21 组参数/延迟组合核验、母线归一化。
- build_figures.py：使用 Python/NumPy/Matplotlib 生成正文全部配图与数值检查。可通过 CJK_FONT 指定中文字体。
- verify_transfer_functions.py：使用 SciPy 的离散传函仿真独立交叉验证两组 PI 的参考和扰动递推。
- build_readable_html.py：Python/Matplotlib/Pandoc 离线 HTML 构建。

复算方法：
1. 解压保持文件结构，在 MATLAB R2024a 运行 design_current_loop_pi_v2.m。
2. Python 可运行 build_figures.py，再运行 verify_transfer_functions.py。
3. 重建 HTML：python build_readable_html.py。

已验证：Python 数值断言、21 种闭环特征根、双输入传函与递推等价、所有图表嵌入、压缩包与独立文件一致。
本环境无 MATLAB R2024a；新版 .m 尚未经过本机 MATLAB 实机运行验证，需复测。
第 3、4 篇正式知乎链接在本环境尚未确认，发布时补入，不猜测链接。
本文使用理想线性 RL 平均模型，不直接作为完整 HERIC 高压样机整定值。知乎排版、图注及公式须在发布前预览。
