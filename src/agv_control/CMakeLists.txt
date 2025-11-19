cmake_minimum_required(VERSION 3.8)
project(agv_control)

# 检查编译器
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)

# 包含目录
include_directories(include)

# 创建电机控制节点
add_executable(motor_controller src/motor_controller.cpp)
ament_target_dependencies(motor_controller 
  rclcpp 
  geometry_msgs 
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  nav_msgs
)

# 创建运动规划节点
add_executable(motion_planner src/motion_planner.cpp)
ament_target_dependencies(motion_planner 
  rclcpp 
  geometry_msgs 
  nav_msgs
)

# 安装目标
install(TARGETS
  motor_controller
  motion_planner
  DESTINATION lib/${PROJECT_NAME}
)

# 导出依赖
ament_export_dependencies(
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  nav_msgs
)

# 安装包配置
ament_package()
