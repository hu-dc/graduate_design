# Go2 leg odometry V0.1

The node estimates base velocity from the 12 encoder positions and velocities, foot forces, and body IMU. Its four URDF chains use FR, FL, RR, RL order, with hip, thigh and calf in each leg. The Jacobian maps encoder velocity to foot velocity relative to the base. Contact-qualified candidates use `-J*dq - omega.cross(foot_position)`. The default K3 applies force, contact age, and force-rate confidence before vector Huber weighting.

## Launch

Build `go2_leg_odometry` with ROS 2 Humble, Unitree's `unitree_go` interface and the Go2 description overlay available.

```bash
source $HOME/unitree_ros2/setup.sh
source $HOME/unitree_go2_ws/install/local_setup.bash
cd $HOME/go2_fastlio2
colcon build --packages-select go2_leg_odometry
source install/local_setup.bash
ros2 launch go2_leg_odometry leg_odometry.launch.py input:=lowstate
```

Use `input:=gazebo use_sim_time:=true` when Gazebo publishes `/sim/joint_states`, `/sim/body_imu` and `/sim/foot_force/{FR,FL,RR,RL}`. Set `urdf_path:=/path/to/go2_description.urdf` to select a different description. Use `config:=/path/to/leg_odometry.yaml` to choose another parameter set.

| Output | Message and semantics |
| --- | --- |
| `/go2_leg_odometry/velocity` | `TwistStamped` at the base origin, expressed in `base`. |
| `/go2_leg_odometry/velocity_imu` | `TwistStamped` at the IMU origin, transformed by the URDF rotation and lever arm. The frame ID matches `go2_fastlio2/imu` in hardware mode and `imu` in Gazebo. Set `imu_output_frame` when remapping the FAST-LIO2 frame. |
| `/go2_leg_odometry/state` | Per-leg FK, relative foot speed, support, contact confidence, final robust weights, K0–K3 and observation validity. Published even when velocity is unavailable. |
| `/go2_leg_odometry/odom` | Trapezoidal integration with the input IMU attitude. Every uninterrupted segment starts a local origin and gets its own `leg_odom_N` frame. Position resets at the next segment. Pose and twist covariance use a conservative placeholder diagonal and require calibration before fusion. |

The real input uses same-message joint state, force and IMU channels. ROS header time is anchored to the host when the stream starts, while elapsed time comes from the millisecond MCU tick. Cross-sensor clock alignment is needed to combine it with LiDAR. In Gazebo the node joins same-stamped force messages to each named joint sample and uses the latest available IMU timestamp at or before that sample. Missing force or stale IMU is reflected in observation validity. External ground truth and SportModeState are evaluation inputs.

The optional `-DGO2_LEG_RESEARCH_BINDINGS=ON` adds a Python module over the production C++ library for offline evaluation. This option needs the system CMake packages for Python development and pybind11.
