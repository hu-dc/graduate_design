cmake_minimum_required(VERSION 3.8)
project(go2_fastlio2_bringup)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(unitree_go REQUIRED)
find_package(urdf REQUIRED)

add_executable(lowstate_to_imu src/lowstate_to_imu.cpp)
target_compile_features(lowstate_to_imu PRIVATE cxx_std_17)
ament_target_dependencies(lowstate_to_imu rclcpp sensor_msgs unitree_go)

add_executable(self_filter src/self_filter.cpp)
target_compile_features(self_filter PRIVATE cxx_std_17)
target_link_libraries(self_filter Eigen3::Eigen)
ament_target_dependencies(self_filter rclcpp sensor_msgs urdf)

install(TARGETS lowstate_to_imu self_filter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch params rviz DESTINATION share/${PROJECT_NAME})
ament_package()
