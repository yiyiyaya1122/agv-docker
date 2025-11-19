cmake_minimum_required(VERSION 3.8)
project(agv_localization)

# 检查编译器
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

# 包含目录
include_directories(include)

# 创建 SLAM/定位节点
add_executable(slam_node src/slam_node.cpp)
ament_target_dependencies(slam_node 
  rclcpp 
  sensor_msgs 
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
)
target_link_libraries(slam_node ${PCL_LIBRARIES})

# 创建里程计节点
add_executable(odometry_node src/odometry_node.cpp)
ament_target_dependencies(odometry_node 
  rclcpp 
  sensor_msgs 
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
)

# 安装目标
install(TARGETS
  slam_node
  odometry_node
  DESTINATION lib/${PROJECT_NAME}
)

# 导出依赖
ament_export_dependencies(
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
)

# 安装包配置
ament_package()
