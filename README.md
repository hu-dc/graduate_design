# 面向颠簸与几何退化环境的四足机器人激光惯性 SLAM

基于 Unitree Go2 和 ROS 2 的仿真研究。围绕腿部运动学、重力方向、地面相对高度与回环约束，评估四足机器人在长坡、通廊和重复结构中的定位误差。

**主分支** 汇集最新公开代码与实验记录。H 项保留为正式基线。代码按研究阶段整理，标签和分支指向同一阶段的固定发布提交。

| 从这里开始 | 研究用途 |
|---|---|
| [全部版本与分支](VERSIONS.md) | 从基础工程到第 21 周 L 项 |
| [H · 正式基线](https://github.com/hu-dc/graduate_design/tree/v0.21.7) | 自适应多约束融合 |
| [J · 在线高度](https://github.com/hu-dc/graduate_design/tree/v0.21.9) | 重力补偿与历史高度锚 |
| [K · 离线对照](https://github.com/hu-dc/graduate_design/tree/v0.21.10) | 使用完整轨迹的高度与纵向校正 |
| [L · 在线候选](https://github.com/hu-dc/graduate_design/tree/v0.21.11) | 当前源码与仿真报告所用版本 |

## 当前候选方案

新增约束在激光匹配后、点云插入前更新状态及协方差。回环在后端独立优化。保留冻结方案与放宽门控的探索性复测。

[本阶段方法](research/l) · [实验统计](results/l) · [仿真场景](worlds/week03)

## 如何阅读结果

[实验报告与中英文图表](results/l/report.md) · [逐日方案](results/l/plan.md) · [分场景误差](results/l/scores.csv) · [消融与触发量](results/l/causal.csv) · [新增场景](results/l/newbags.csv)

14 个布局各两包，按首姿对齐。先取布局内中位数，再跨布局取中位数。单位为毫米。另有两包缓坡专项与两包新增场景，未混入下表。

| 方法 | 高度 RMSE | 水平 RMSE | 三维 RMSE | 小高差达标 |
|---|---:|---:|---:|---:|
| 本地激光惯导基线 | 172.82 | 256.57 | 557.18 | 0/24 |
| 激光惯导与腿速 | 190.72 | 172.44 | 309.98 | 0/24 |
| 多尺度离线修正 | 15.88 | 143.95 | 147.07 | 15/24 |
| 在线纵向与高度融合 | 27.11 | 159.67 | 164.03 | 5/24 |
| 在线融合与随动回环 | 23.51 | 143.28 | 147.50 | 3/24 |

![各方案综合误差](results/l/figures/zh/accuracy.png)

随动回环降低了整体误差，同时减少了达标的小高差区段。放宽速差门控改善了折角通廊，却使其他布局退化，详见[追加配对记录](results/l/extra/paired_with_primary.csv)。新布局各采集一次，追加方案已经看过场景结果。H 仍为研究正式基线。

## 本版工具

已在独立 ROS 2 Humble 工作区编译三个包。使用 Python 3 标准库即可从 28 份逐包统计复核汇总表，无需 ROS 或原始包。

```bash
python3 tools/check_results.py
```

[仿真前端回放入口](tools/replay.py) 需要先构建本版并加载 install/local_setup.bash。使用 NumPy、SciPy、vqf 2.1.2 和与本版兼容的预处理输入。以下是接口示例，仓库未提供原始传感器数据。输出目录必须尚不存在。

```bash
python3 tools/replay.py --help
python3 tools/replay.py INPUT_DIR observations_l1.bin OUTPUT_DIR
```

- INPUT_DIR 下 imu.bin 每条为纳秒时间戳 int64 和六个 double（角速度三轴、加速度三轴）。cloud.bin 每帧以起止纳秒 int64 和点数 uint32 开头，随后每点 24 字节，含五个 float（坐标、强度、时间）、uint16 线号和两字节填充。
- 每条腿速观测以 uint32 标记后续 CDR 消息字节数，消息类型为 go2_leg_odometry/msg/LegVelocity。[输入解析](src/fast_lio/src/week8_replay.hpp) 和 [仿真参数](tools/frontend.json) 给出具体约定。
- 入口只运行前端。默认采用冻结门控，`--open-rate` 为追加对照。回放中先顺序生成惯性姿态，再按时戳逐帧读取，腿速允许 5 毫秒同步余量。在线指逐帧状态更新，尚未验证实机实时性能。
- [Gazebo 世界](worlds/week03) 与 [新增路线](research/l/configs/routes.json) 用于描述场景。仓库不包含运动策略权重、完整仿真驱动与采集服务。

## 目录与构建

- [src](src) 包含 FAST-LIO2 派生前端、Go2 腿部里程计和传感器接口。腿速模型使用关节位置、速度、足力和机身角速度。
- [research](research) 按阶段保留方法代码与评价片段，包含历史点云配准和位姿图求解器。部分 Python 模块依赖原研究环境的辅助模块、预计算特征或历史图，供阅读和迁移，不能直接批量复现实验。
- [版本索引](VERSIONS.md) 记录已收录阶段。分支可继续开发，带注释的标签用于定位发布时的固定快照。

使用 Ubuntu 22.04、ROS 2 Humble、colcon、Eigen3、PCL、OpenMP 以及 [Unitree ROS 2](https://github.com/unitreerobotics/unitree_ros2) 的 `unitree_go` 消息包。在安装依赖并加载该消息包工作区后，于仓库根目录执行以下命令。无需连接机器人。

```bash
source /opt/ros/humble/setup.bash
# 加载已构建的 unitree_go 所在工作区的 install/local_setup.bash
ros2 pkg prefix unitree_go
MAKEFLAGS=-j2 colcon build --base-paths src --executor sequential --cmake-args -DFAST_LIO_WITH_LIVOX=OFF -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

只发布仿真研究内容。排除原始 bag、原始轨迹、点云、模型权重、个人笔记、机器配置、构建目录及本地 Git 历史。结果表是已有实验的统计量。历史实验中的内部参照不能代替对外部完整系统的独立评测。

## 上游与许可

本项目包含 [FAST_LIO](https://github.com/hku-mars/FAST_LIO)、[IKFoM](https://github.com/hku-mars/IKFoM) 和 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 相关代码。保留[前端随附许可](src/fast_lio/LICENSE)、原作者声明和各包元数据。前端随附 GPL v2 文本与历史 package.xml 中的 BSD 标记不一致，请按具体组件核查使用条件。此处未对整个仓库重新授权。
