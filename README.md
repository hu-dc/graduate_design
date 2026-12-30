# 几何自适应融合

算法分支 `geometry-weighted`　版本 `geometry-weighted-v1.0`

对扫描平移信息矩阵的最小特征值做指数平滑。低于0.075全权，超过0.15停用新增项，中间线性过渡。扣除已有纵向项后写回状态，保护几何丰富场景。

更新发生在激光配准之后、地图插入之前。仅评估仿真预处理输入，腿速由足端接触与关节状态计算。

[实现](src/fast_lio/src/terrain.cpp) · [默认开关](tools/replay.py) · [旧版本记录](VERSIONS.md)

下方目录中的历史评估对应各自快照。当前分支固定前端开关，未携带原始仿真包。ROS 2 Humble 编译后执行 `python3 tools/replay.py INPUT OBSERVATIONS OUTPUT`，INPUT 包含 cloud.bin 与 imu.bin，OBSERVATIONS 为 observations_l1.bin，OUTPUT 为新目录。
