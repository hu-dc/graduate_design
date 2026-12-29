cmake_minimum_required(VERSION 3.8)
project(fast_lio)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(OpenMP REQUIRED)
find_package(go2_leg_odometry REQUIRED)
find_package(Threads REQUIRED)

option(FAST_LIO_WITH_LIVOX "Build Livox CustomMsg input when the driver is installed" ON)
if(FAST_LIO_WITH_LIVOX)
  find_package(livox_ros_driver2 QUIET)
endif()

rosidl_generate_interfaces(${PROJECT_NAME} "msg/Pose6D.msg" "msg/GeometryDiagnostics.msg"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)

add_executable(fastlio_mapping src/laserMapping.cpp include/ikd-Tree/ikd_Tree.cpp
  src/terrain.cpp src/preprocess.cpp src/leg_shadow.cpp src/geometry_monitor.cpp src/joint_fusion.cpp)
target_include_directories(fastlio_mapping PRIVATE include ${PCL_INCLUDE_DIRS})
target_compile_definitions(fastlio_mapping PRIVATE ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")
target_link_libraries(fastlio_mapping
  ${PCL_LIBRARIES} Eigen3::Eigen OpenMP::OpenMP_CXX Threads::Threads
)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86|i.86|amd64|AMD64)")
  include(ProcessorCount)
  ProcessorCount(cpu_count)
endif()
if(cpu_count GREATER 4)
  target_compile_definitions(fastlio_mapping PRIVATE MP_EN MP_PROC_NUM=3)
elseif(cpu_count GREATER 3)
  target_compile_definitions(fastlio_mapping PRIVATE MP_EN MP_PROC_NUM=2)
else()
  target_compile_definitions(fastlio_mapping PRIVATE MP_PROC_NUM=1)
endif()

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(fastlio_mapping ${cpp_typesupport_target})
ament_target_dependencies(fastlio_mapping
  rclcpp geometry_msgs nav_msgs sensor_msgs std_srvs visualization_msgs tf2_ros pcl_conversions
  go2_leg_odometry
)
if(FAST_LIO_WITH_LIVOX AND livox_ros_driver2_FOUND)
  target_compile_definitions(fastlio_mapping PRIVATE FAST_LIO_WITH_LIVOX)
  ament_target_dependencies(fastlio_mapping livox_ros_driver2)
endif()

install(TARGETS fastlio_mapping DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_package()
