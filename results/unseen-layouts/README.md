# 独立布局泛化 · Unseen Layouts v1.0.0

[评测报告](report.md) · [预登记](design.md) · [仿真包索引](bag_index.md) · [逐日检查](data/daily.csv)

本版只扩展评测，沿用历史冻结参数。在 FAST-LIO2 递推估计中使用腿速、历史高度约束和约四秒的水平位移一致性检查。几何自适应分支按平滑信息矩阵最小特征值调整水平权重，固定分支取单位权重。两者分别进行反向候选检索、序列与位移核验、离线水平图优化。比较使用相同轨迹窗口，外部传感器组合另行注明。单程泄水槽检验无回访行为。起伏涵洞检验弱几何与颠簸的交叉条件。

## 离线复核

从本目录运行以下命令，使用 Python 3、NumPy、Matplotlib 和中文字体 Noto Sans CJK JP。第一条命令仅在内存重建世界，核对世界摘要和路线。

```bash
python3 protocol/generate.py
python3 tools/stats.py
python3 tools/verify.py
python3 tools/plots.py
```

生成器可选参数为已有的 worlds/week03 目录，写出时需要 Gazebo 的 gz sdf 命令，拒绝覆盖同名目录。逐包与逐运行统计可由公开表格复算。输入表中 raw 是数据库摘要，world 是场景摘要。scores 为激光时间轴，matched 为图像时间轴，main 是正式共同窗，overlap 仅作诊断，ours 仅包含本文。trials 的 updates 空白表示没有成功的计数证据。GeoFlow-SLAM 的辅助建图配置回退和异常退出详见报告。

原始仿真包、程序二进制、轨迹及运行日志未上传。tools/evaluate.py、visual.py、diagnose.py 和 texture.py 是原始输出评分与检查脚本，需要本地 inputs、release、benchmark 和 stream 数据以及 SciPy 与 OpenCV。tools/bench.py、contact.py 另需原研究工作区的历史适配器。公开材料支持统计复算及场景重建，不能仅凭这些文件重放全部系统。
