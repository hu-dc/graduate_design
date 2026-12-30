# GeoFlow-SLAM 仿真输入适配

使用[上游实现](https://github.com/HorizonRobotics/GeoFlowSlam)提交 `40c89ab003700fcaf5847069142c8754da05bbd5` 的完整跟踪、建图和回环流程。使用机身惯性、彩色深度图和按开关提供的机身速度。机身速度由本项目运动学预处理提供，这项比较评估整套系统。没有使用仿真真值当里程计。

1. 指定环境变量 `GEOFLOW_ROS` 为上游 Examples/ROS2/RGB-D-Inertial 目录。安装 ROS 2 Humble、NumPy、SciPy、OpenCV。数据根目录应有 runs/NAME/raw/raw_0.db3、runs/NAME/tf.json、data/features/NAME/legs.csv 及 inputs/NAME_l1/leg_inputs.bin。运行 `python3 /path/to/convert.py NAME` 生成 stream/NAME。转换器仅支持本研究消息布局与标定。深度由米转毫米，彩色和深度原时间戳严格配对，外参从模拟器静态变换计算。
2. 对上游 Examples/RGB-D-Inertial/rgbd_inertial.cc 的副本应用 driver.patch，使用已有上游库与 ABI，编译离线入口时加 `-fno-access-control`。补丁等待异步跟踪结果及跟踪线程退出，避免导出时仍有未处理帧。未替换上游估计器。按上游许可使用。构建计数器可用 `g++ -shared -fPIC -O2 usage.cpp -ldl -o usage.so`。
3. 启用 ICP，分别使用 0.yaml 与 1.yaml。以输出目录为工作目录，从 stream/NAME 链接 rgb、depth、imu，设置 LD_PRELOAD 为计数器绝对路径，入口实参依次为词典、配置、工作目录、assoc.txt。两组各重复三次，四核交替，限制 OpenMP、OpenCV 与 OpenBLAS 为单线程。以最后一行 OdomUpdate 核验调用和成功次数，计数器要求与上游符号一致。输出时间戳以毫秒给出，评分转换为秒并将相机位姿转到激光中心。
4. 退出失败、配置与调用不符或支持时间不足 95% 的轨迹只保留诊断数据。高纹理设备区复用此前同配置三组。不同时间窗的重复结果不可直接混排。
