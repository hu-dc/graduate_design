# 原生回环与全局轨迹 · Global Loops v1.0.0

[完整报告](report.md) · [回放索引](bag_index.md) · [逐日检查](data/daily.csv)

沿用 adaptive-loop-v1.0.0 和 paired-odometry-v1.0.0 的算法与传感器约定。前端输出激光中心轨迹。后端以腿速里程计检索时间隔离的反向候选，经局部点云对齐、运动学间距和位移门控、延迟确认后优化水平轨迹。真值仅用于评分。提交边不等于命中的独立正标签。KISS-SLAM 的原生边、Cartographer 的跨子图约束与本文回环分别统计。

## 公开复算

在此目录执行下列命令。需要 Python 3、NumPy、Matplotlib 和 Noto Sans CJK JP 字体。第二步使用 Python 标准库独立核验全部布局差值。

```bash
python3 tools/stats.py
python3 tools/verify.py
python3 tools/plots.py
```

scores.csv 保存每包共同窗统计。open 与 closed 是本文开关，kisslocal 与 kiss 是纯激光局部与全局，local、off、carto、high 是三维制图局部、关跨子图、默认和提高门限。ate、xy、z、endpoint、rpe_mm 的单位是毫米，rpe_deg 为度。differences.csv 正值表示候选误差较低。分组和布局命名见报告。trace.csv 记录查询和位姿残差，秒、米与度。counts.csv 的正标签空值表示未套用往返标签，环线单独使用 ring_events.csv。历史单向 C 与 D 分别为旧激光惯导回环及旧腿速融合回环。

## 原始复核边界

公开版不包含原始仿真包、完整传感器输入、第三方构建产物和旧工作区。lock、replay、candidates、evaluate、diagnostic 和 timeline 脚本为依赖归档的审计代码，需要原工作区及其 ROS 环境。在研究目录按此顺序运行。replay 只补四包环线，已有输出自动跳过。发布的数值足以重建汇总表和双语图，不足以从头执行传感器回放。版本和输入摘要见 data/frozen.csv 与 data/inputs.csv。
