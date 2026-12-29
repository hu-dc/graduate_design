cmake_minimum_required(VERSION 3.16)
project(go2_leg_odometry VERSION 0.1.0 LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unitree_go REQUIRED)
find_package(urdf REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LegState.msg" "msg/LegDiagnostics.msg" "msg/LegVelocity.msg"
  DEPENDENCIES std_msgs geometry_msgs)
rosidl_get_typesupport_target(cpp_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(leg_observation STATIC src/contact_state.cpp src/single_support_gate.cpp
  src/velocity_bias.cpp src/velocity_covariance.cpp src/time_alignment.cpp
  src/velocity_transform.cpp src/observation_manager.cpp
  src/leg_measurement_model.cpp)
target_compile_features(leg_observation PUBLIC cxx_std_17)
set_target_properties(leg_observation PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(leg_observation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(leg_observation Eigen3::Eigen)

add_library(leg_kinematics STATIC src/kinematics.cpp src/estimator.cpp)
target_compile_features(leg_kinematics PUBLIC cxx_std_17)
set_target_properties(leg_kinematics PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(leg_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(leg_kinematics Eigen3::Eigen leg_observation)
ament_target_dependencies(leg_kinematics urdf)

add_executable(leg_odometry_node src/leg_odometry_node.cpp)
# The node compiles against its own interfaces before they are installed.
target_include_directories(leg_odometry_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>)
target_link_libraries(leg_odometry_node leg_kinematics "${cpp_typesupport}")
ament_target_dependencies(leg_odometry_node rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs unitree_go urdf)

add_executable(week08_tests test/week08_tests.cpp)
target_link_libraries(week08_tests leg_observation Eigen3::Eigen)

add_executable(replay_week07 test/replay_week07.cpp)
target_link_libraries(replay_week07 leg_kinematics leg_observation Eigen3::Eigen)
ament_target_dependencies(replay_week07 urdf)

option(GO2_LEG_RESEARCH_BINDINGS "Build Python bindings for the controlled offline evaluation" OFF)
if(GO2_LEG_RESEARCH_BINDINGS)
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
  find_package(pybind11 REQUIRED)
  pybind11_add_module(go2_leg_research test/research_bindings.cpp)
  target_link_libraries(go2_leg_research PRIVATE leg_kinematics)
  install(TARGETS go2_leg_research LIBRARY DESTINATION lib/${PROJECT_NAME})
endif()

install(TARGETS leg_kinematics leg_observation EXPORT export_leg_kinematics ARCHIVE DESTINATION lib)
install(TARGETS leg_odometry_node replay_week07 week08_tests DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_leg_kinematics HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 urdf rosidl_default_runtime)
ament_package()
