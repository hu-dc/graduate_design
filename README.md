# 四足机器人激光惯性 SLAM · 自适应位移融合与反向回环

**长距离原生回环对照 · long-loop-benchmark-v1.0.0**　[复核说明](results/long-loop-benchmark/README.md) · [同包结果与失败案例](results/long-loop-benchmark/report.md)

五类仿真场景、十个独立录制包。保持原生子图编号差和两套算法参数冻结。

**腿式融合原生回环复核 · native-leg-loops-v1.0.0**　[复算说明](results/native-leg-loops/README.md) · [结果与限制](results/native-leg-loops/report.md)

保持算法参数冻结。复用仿真包核对原作者 KILO 回环开关。原生默认组与子图间隔诊断分列。

**独立布局泛化 · unseen-layouts-v1.0.0**　[复算说明](results/unseen-layouts/README.md) · [结果与限制](results/unseen-layouts/report.md)

保持算法参数冻结。对三种新布局各采集两个种子，按同包共同窗评价前端与全局轨迹，保留跨模态失败。

**融合消融与交互 · fusion-ablation-v1.0.0**　[复算说明](results/fusion-ablation/README.md) · [结果与限制](results/fusion-ablation/report.md)

保持算法参数冻结。分别核查腿速、水平权重、历史高度更新与回环门控，比较两种前端的回环收益。主弱几何改善明显，未证实稳定正交互。

**原生回环与全局轨迹 · global-loops-v1.0.0**　[复算说明](results/global-loops/README.md) · [结果与限制](results/global-loops/report.md)

保留冻结算法。反向核验回环在主实验弱几何四包均改善，四包同向回访均未触发。完整系统与前端消融分开报告。

**配对里程计评测 · paired-odometry-v1.0.0**　[同输入前端与运动学消融](results/paired/README.md) · [逐场景结果和局限](results/paired/report.md)

本版保留下述估计器与参数，按共同时间窗评估无回环前端。八个条件下融合前端整段三维误差均较低，但部分短时精度与跨模态结果由其他方案领先。

**Adaptive Loop · v1.0.0**　[算法版本目录](VERSIONS.md) · [仿真结果与失败样本](results/benchmark/README.md) · [GeoFlow-SLAM 适配](research/geoflow/README.md)

研究颠簸路面和几何退化下的 Go2 定位。仅验证仿真回放。激光、惯性、关节和足力用于估计，真值只用于评价。

## 算法

1. [在线前端](src/fast_lio/src/terrain.cpp) 在激光更新后统计约四秒的水平位移分歧。用平移信息矩阵最小特征值的指数平均控制腿速权重。强几何停止新增修正，弱几何保留更新，扣除已有纵向项，单步限幅 5 毫米。通过状态与协方差进入下一次预测和增量地图。
2. [回访检索](tools/revisit.py) 以一秒历史节点、两秒查询、至少 30 秒隔离检索反向候选，使用腿速积分提供初值，做局部点云水平配准。距离门限 1.1 米，位移核验上限 2.5 米。兼容的后一观测可回补前一条匹配。大漂移真回访也可能被拒绝。
3. 首节点固定，五次鲁棒迭代优化平面位置，将整体修正插回扫描轨迹。此步为离线后端，无全局地图反馈。高精度前端可能因回环产生终点退化。本文保留全部退化及竞品领先的场景。

## 仿真回放

使用 Ubuntu 22.04、ROS 2 Humble、Unitree 消息包、PCL、Eigen、NumPy、SciPy 和 vqf。在加载 ROS 与消息工作区后运行。原始包、词典和第三方二进制未公开。

```bash
MAKEFLAGS=-j2 colcon build --base-paths src --executor sequential --cmake-args -DFAST_LIO_WITH_LIVOX=OFF -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
python3 tools/replay.py INPUT observations_l1.bin ESTIMATE
python3 tools/revisit.py ESTIMATE legs.csv INPUT/cloud.bin FINAL
python3 tools/check_benchmark.py
```

INPUT 含 cloud.bin、imu.bin。observations_l1.bin 与 legs.csv 来自同一时钟的腿速度预处理。ESTIMATE 须为新目录，含 scans.csv 和 tilt.csv。预处理激光每扫描头部为小端 int64 起止纳秒与 uint32 点数，点长 24 字节，前三项为 float32 坐标。腿速 CSV 前两列为纳秒和有效标志，第 10–12 列为机体速度（米每秒）。后端输出 trajectory.txt 为秒、米和四元数 xyzw，edges.csv 记录匹配。相机、机体和激光外参对应本研究仿真平台。

![正式同包对比](results/benchmark/figures/zh/3.png)

历史结果按各版本独立解释。原有许可证及上游声明随代码保留，[前端许可](src/fast_lio/LICENSE)。
