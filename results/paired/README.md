# 配对里程计评测 · Paired Odometry v1.0.0

[评测报告](report.md) · [输入索引](bag_index.md) · [验收](data/daily.csv) · [冻结清单摘要](data/locks.csv)

沿用 adaptive-loop-v1.0.0 的算法与参数。本版只增加评测和图件。先将轨迹转换到同一个激光中心，再取所有参与方法的共同时间。仅在同传感器且其他实现相同的开关之间解释单个模块。详细上游实现、时间门槛和异常记录见报告。

## 复算统计与重绘

在本目录运行，依赖 Python 3、NumPy、Matplotlib 和 Noto Sans CJK JP 字体。

```bash
python3 tools/aggregate.py
python3 tools/figures.py
```

公开数据足以复算汇总、胜平负、条件差值和图件。原始仿真包、完整传感器流和轨迹未发布。原始复核脚本依赖研究工作区的早期归档。仅在具备这些归档和相应 Python 环境时按 compute.py、extend.py、independent.py 顺序运行。前两者沿用冻结坐标转换和计分代码，最后一个独立读取五种配置的原始位姿。data/check.csv 保存复算差异。

## 表格说明

- fast、point、A 分别为 FAST-LIO2、Point-LIO 移植和本文纯激光惯性基础版。B 加腿速。bodyA、bodyB 为机身惯导对应开关，leg00、leg10 为 Leg-KILO 运动学关闭与开启。local 是 Cartographer 局部轨迹，aloam 是 A-LOAM。open 为冻结前端，closed 为完整回环系统。GeoFlow-SLAM 的 off、on 表示关闭与开启速度输入。
- front.csv 每行是一包的一种配置。F01 至 F08 按序号减一后的三个二进制位表示弱几何、起伏和少纹理。ate、xy、z、endpoint 和 rpe_mm 单位为毫米，rpe_deg 为度，start 与 end 为秒。source 指复用的归档。配对收益越大越好，factors.csv 的变化量越大则退化越多。
- extended.csv 先在各包共同时间窗计分，layouts.csv 先聚合重复，repeated.csv 为跨布局统计。system.csv 的 overlap 只用于失败诊断。updated_figures.csv 的路径相对于原研究文档根目录。

[历次重绘图件](illustrations) · [在线地形融合图件](../l/figures) · [冻结基准图件](../benchmark/figures)
