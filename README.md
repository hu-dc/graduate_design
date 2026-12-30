# 几何与残差混合权重

算法分支 `residual-blend`　版本 `residual-blend-v1.0`

在几何权重上乘以0.79至1的残差门控权重，减轻微小分歧造成的累计修正。该参数为开发集事后尝试，未用于正式冻结组合。

更新发生在激光配准之后、地图插入之前。仅评估仿真预处理输入，腿速由足端接触与关节状态计算。

[实现](src/fast_lio/src/terrain.cpp) · [默认开关](tools/replay.py) · [旧版本记录](VERSIONS.md)

下方目录中的历史评估对应各自快照。当前分支固定前端开关，未携带原始仿真包。ROS 2 Humble 编译后执行 `python3 tools/replay.py INPUT OBSERVATIONS OUTPUT`，INPUT 包含 cloud.bin 与 imu.bin，OBSERVATIONS 为 observations_l1.bin，OUTPUT 为新目录。
