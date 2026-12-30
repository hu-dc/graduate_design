# 在线水平位移融合

算法分支 `horizontal-fusion`　版本 `horizontal-fusion-v1.0`

使用重力正交平面上的四秒腿速积分和激光位移差。至少32个有效观测且方向稳定才写回位置和协方差，每步限制5毫米。持续校正可能增大终点偏差。

更新发生在激光配准之后、地图插入之前。仅评估仿真预处理输入，腿速由足端接触与关节状态计算。

[实现](src/fast_lio/src/terrain.cpp) · [默认开关](tools/replay.py) · [旧版本记录](VERSIONS.md)

下方目录中的历史评估对应各自快照。当前分支固定前端开关，未携带原始仿真包。ROS 2 Humble 编译后执行 `python3 tools/replay.py INPUT OBSERVATIONS OUTPUT`，INPUT 包含 cloud.bin 与 imu.bin，OBSERVATIONS 为 observations_l1.bin，OUTPUT 为新目录。
