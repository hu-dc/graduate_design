# 融合消融与交互 · Fusion Ablation v1.0.0

[研究报告](report.md) · [开关和依赖关系](design.md) · [输入与共同窗](bag_index.md) · [每日验收](data/daily.csv)

本版沿用冻结前端和反向核验回环。固定连续权重对有效水平残差取单位权重，几何自适应按平滑的几何信息最小特征值降权，并按相同比例抵扣已有纵向修正。各自从本身轨迹检索候选，保持相同查询相位和后端核验规则。前端和后端的交互量衡量两种前端下回环收益之差。11 个单元的交互中位接近零，不能把两个模块的改善简单相加。

## 复算公开表格与图件

在本目录运行，使用 Python 3、NumPy、Matplotlib 和 Noto Sans CJK JP 字体。第二步仅使用标准库，以相反的求差顺序验证交互。

```bash
python3 tools/stats.py
python3 tools/check.py
python3 tools/plots.py
```

- matrix.csv 每包五条记录。fixed 为固定连续，adaptive 为几何自适应，residual 为残差权重，后缀 _loop 表示开启回环。F01 至 F08 按序号减一后的三位二进制编码弱几何、起伏与少纹理。wall、pier、bay 为挡板、栈道、错位柱列。扩展布局各两包。
- ate、xy、z、endpoint、rpe_mm 单位为毫米，rpe_deg 为度。levels.csv 是历史平台高差。historical.csv 的 loop 为往返高度残差。enabled 为 1 表示开启。effects.csv 的正值表示候选误差更低，interaction 的正值表示自适应下回环收益更大。
- 候选及回环表中 single 为仅配准，gate 为运动学门控，strict 为严格时序，delayed 为延迟确认，guard 为附加位移核验。相位 0 为主查询。候选距离单位米，角度单位度。
- fixed.py、matrix.py、inherit.py 依赖原研究目录与 ROS 环境，分别负责补跑固定权重、重建同窗四格、审计历史开关。原始仿真包、完整轨迹、第三方程序与本机日志不公开。公开表可独立复算统计和双语图。
