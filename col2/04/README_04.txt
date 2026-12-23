V2.1 编辑复核版。所有 .slx、MAT、三份根目录 .m 和 9 张 PNG 沿用 V2。请在副本运行。
Python 3 + NumPy + SciPy，进入 verify_extra 后执行 python reaudit04.py .. 核对随包 MAT。python long_window.py 复算连续事件长窗。旧 replica.csv 中 A50_coherent 采用整周期不含右端点，check04.csv 中 A50_inclusive 采用 MATLAB 开环短窗规则，仅对 cl=0 有意义。cl=1 的 Python 与 Simulink 逐拍边沿不同。勿用闭环微差作物理精度声明。
重新出图时用 geometry04.png 和 period04.png 恢复刊用图1、图7b，再执行 node compile_html_part04.js。