# 多尺度高度融合 · Go2 SLAM

算法分支 `multiscale-height`　版本 `multiscale-height-v1.0`　历史快照 `v0.21.10`

## 方法与边界

完整轨迹上估计纵向位移校正和不同尺度的高度变化，比较局部高差保留和长程漂移。仅作离线参考。

## 复现说明

继承 J 前端，estimate.py 利用完整轨迹进行离线修正。高度误差中位数 15.88 mm，不能作为在线指标。

[本阶段方法](research/k) · [实验统计](results/k) · [仿真场景](worlds/week03)

前端沿用 J 版。本阶段变更集中在诊断、离线计算或评价。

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
