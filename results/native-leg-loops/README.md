# Leg-KILO 原生回环复核 · Native Leg Loops v1.0.0

[完整结果](report.md) · [输入索引](bag_index.md) · [执行登记](design.md) · [逐日核对](data/daily.csv) · [程序与配置摘要](data/sources.csv)

使用[原作者代码 f3a5bd2e](https://github.com/ouguangjun/Leg-KILO/tree/f3a5bd2edd08cdc4decb2793fea426ea48949a08)的 KILO 运动学与激光惯性前端，保留关键帧、子图、欧氏候选、small_gicp 验证、Ceres 优化和原生 TUM 导出。本文保持 adaptive-loop-v1.0.0 的几何自适应水平位移融合与反向回环核验。两套系统分别开关自己的回环。关闭作者回环时里程计图仍工作。不要用原始局部轨迹代替该对照。

作者默认最小编号差 50，本次最多 20 个子图。默认组没有候选，不能用于估计满足检索条件时的回环收益。short 只用于独立诊断。正式比较按每包的配对交集重算，按布局聚合，历史数据与新布局分层。

## 公开表格复算

在本目录使用 Python 3、NumPy、Matplotlib 与 Noto Sans CJK JP 字体。统计和制图仅依赖公开表格。

```bash
python3 tools/stats.py
python3 tools/verify.py
python3 tools/plots.py
```

scores 中 local 为局部对照，loops 为作者开关，ours 为本文开关，global_pair 为全局对照，four 为四输出交集，others 为外部多系统交集。front、off、on 依次表示作者局部、关回环后端、开回环后端，open、closed 是本文无环与完整输出。rep 为零才进入主表。运行哈希与收尾记录见 runs 和 graph。

## 本地复现依赖

不分发第三方源码、仿真包、点云、原始轨迹或编译产物。完整回放需要本地研究目录与原包，不能仅靠公开仓库重跑。原生构建使用 ROS 2 Humble、Eigen 3.4、Ceres 2.1、PCL、TBB、Unitree 和 Livox 消息依赖。将干净检出的作者仓库置于本实验目录下的 upstream，使用 CMake 源目录 upstream/legkilo、构建目录 build、显示组件编译开启。编译作者程序后，tools/build.py driver audit link 从同一构建读取编译链接参数，生成无计数和有计数两个离线入口。编译器访问选项用于调用作者的内部同步接口和读取停机后的候选记录。计数器添加在独立编译副本的运动学更新之后，不改作者工作树。tools/driver.cc 将仿真输入送到原处理函数并调用原生输出器。

完整复现脚本按原工作区相对目录组织。tools/intake.py 检查已有输入并生成只留本机的 paths.json。tools/run.py pilot 及 tools/pilot.py 做等价检查，main 执行配对，tools/extra.py 仅处理预登记的诊断包。tools/score.py 和 tools/events.py 需要原生输出、历史标签和仓库根目录 tools/revisit.py。该文件与第22周冻结后端摘要一致。公开表格复算无需 ROS 或作者源码。
