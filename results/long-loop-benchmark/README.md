# 长距离原生回环对照 · long-loop-benchmark-v1.0.0

[实验报告](report.md) · [仿真输入索引](bag_index.md) · [验收记录](data/daily.csv) · [封存设计](design.md)

这个版本增加长路线和评测工具，保留 adaptive-loop-v1.0.0 与 native-leg-loops-v1.0.0。仅做离线 Gazebo 数据比较。

- 原作者使用 Leg-KILO 的 KILO 激光、机身惯导与运动学联合前端，关键帧构建子图，按估计子图原点进行半径检索，以原生 small_gicp 验证相对位姿并交给 Ceres。关闭回环仍优化里程计图。编号差至少 50，半径 10 米，原生示例关闭 KISS-Matcher。Go2 的关节顺序、机身参考点、足力、雷达参数和外参沿用上个版本的仿真适配。新增记录器在检索返回后保存输入和候选，不改检索、配准或求解。
- 本文在冻结的激光惯导前端中融合腿速及水平位移约束，复用同一条前端轨迹，以腿速辅助的平面位置和反向朝向筛选历史，点云配准后经相邻匹配核验，再稳健求解水平修正。查询相位为零，同向环线是该策略的限制。两套系统分别使用自己的惯导与腿部输入，比较整套系统，不能据此单独排序检测器。
- 两个种子各录一包，首种子另有两轮开关配对。十个 bag 才是十份独立输入。首轮用于主表，额外进程只度量重复性。事件、边和扫描不能混作独立样本。

## 复核发布数据

在本目录使用 Python 3、NumPy、PyYAML、Matplotlib 和 Noto Sans CJK JP。先核对文件，再由表格复算配对统计、结构门槛、覆盖率与图表。

```bash
sha256sum --quiet -c SHA256SUMS
python3 tools/stats.py
python3 tools/verify.py
python3 tools/plots.py
```

原始包、ONNX、点云、机器环境、二进制及私有路径不公开。复算汇总不需要 ROS。全链路重放另外需要本地研究工作区、Go2 仿真插件、控制器、ROS 2 Humble、Gazebo Classic、原作者源码和上一版本的离线驱动构建产物。发布的脚本用于复核流程，不能只靠仓库从零重录。地图生成脚本仅供独立工作目录使用，输出限于 go2_gazebo/src/go2_gazebo/worlds/week03。无需运行生成器即可复核表格。

## 文件与口径

- configs/routes.json 固定路线和种子。scripts/pack.py 和 tools/body.py 从同一数据包转换输入。scripts/points.py 逐帧核对过滤后的点，保留点时间。paths.json 是本地字典，键为包名，值按顺序为输入目录、kin.bin 与 poses.npz 路径。
- tools/trace.py 复用上版编译参数和原版静态库，tools/run.py 与 tools/repeat.py 执行原生开关。tools/observed.py 只记录本文候选。tools/score.py 在激光中心计算误差，tools/events.py 对照检索快照和真值，tools/cross.py 换用首帧局部坐标独立复核。
- data/scores.csv 的 ate、xy、z、endpoint、mm100、jump 分别是三维、水平、高度、共同终点、终点归一至每百米和最大相邻误差向量变化，单位毫米。rpe_mm 和 rpe_deg 是一秒相对误差。tail_s 相对于记录评分段结束。原作者前端、关闭回环图、开启回环图对应 front、off、on，本文无环和有环为 open、closed。rep 为 0 的记录进入主表。四种后端输出统一交集为 four，成对交集单列。
- 仅真值有效且共同覆盖不低于 95% 的结果进入对应精度表。场景内两个种子取中位数，完整场景等权。effects.csv 中的正数表示右侧方法误差较小，1 毫米以内判平。时间和内存只反映共享主机的离线回放。
