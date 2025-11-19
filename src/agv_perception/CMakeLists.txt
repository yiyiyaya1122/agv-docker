cmake_minimum_required(VERSION 3.8)
project(agv_perception)

# 检查编译器
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 设置 C++ 标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# 设置 CMake 策略
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0079)
  cmake_policy(SET CMP0079 NEW)
endif()

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pcl_msgs REQUIRED)

# 查找PCL
find_package(PCL REQUIRED COMPONENTS common io filters segmentation features visualization)

# 查找OpenCV
find_package(OpenCV REQUIRED)

# 查找Eigen3
find_package(Eigen3 REQUIRED)

# 包含目录
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
)

# 添加编译定义
add_definitions(${PCL_DEFINITIONS})

# 创建激光雷达感知节点
# add_executable(lidar_perception_node 
#   src/lidar_perception_node.cpp
#   src/lidar_perception.cpp
# )

# 设置目标属性
# set_target_properties(lidar_perception_node PROPERTIES
#   CXX_STANDARD 17
#   CXX_STANDARD_REQUIRED ON
# )

# 添加依赖
# ament_target_dependencies(lidar_perception_node 
#   rclcpp 
#   sensor_msgs 
#   geometry_msgs 
#   cv_bridge
#   image_transport
#   tf2
#   tf2_ros
#   tf2_sensor_msgs
#   nav2_msgs
#   pcl_conversions
#   visualization_msgs
#   std_msgs
#   pcl_msgs
# )

# # 链接库
# target_link_libraries(lidar_perception_node 
#   ${PCL_LIBRARIES}
#   ${OpenCV_LIBRARIES}
# )

# 添加包含目录
# target_include_directories(lidar_perception_node PRIVATE
#   include
#   ${PCL_INCLUDE_DIRS}
# )

# ==================== Pcl Clip 模块 ====================
add_executable(lidar_clip 
  src/pcl_clip/pcl_clip.cpp 
  src/pcl_clip/pcl_clip_main.cpp
)
target_include_directories(lidar_clip PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
ament_target_dependencies(lidar_clip 
  rclcpp 
  sensor_msgs
  std_msgs
  pcl_conversions
  pcl_msgs
)
target_link_libraries(lidar_clip 
  ${PCL_LIBRARIES}
)

# ==================== Remove Ground 模块 ====================
add_library(remove_ground 
  src/remove_ground/remove_ground.cpp
)
target_include_directories(remove_ground PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
  ${Eigen3_INCLUDE_DIRS}
)
ament_target_dependencies(remove_ground
  rclcpp
  sensor_msgs
  std_msgs
  pcl_conversions
  pcl_msgs
)
target_link_libraries(remove_ground
  perception_types
  ${PCL_LIBRARIES}
)

# 创建激光雷达模拟器节点
add_executable(lidar_simulator src/lidar_simulator.cpp)
ament_target_dependencies(lidar_simulator 
  rclcpp 
  sensor_msgs
  std_msgs
  pcl_conversions
  pcl_msgs
)
target_link_libraries(lidar_simulator 
  ${PCL_LIBRARIES}
)

# 安装目标
install(TARGETS
  lidar_clip
  lidar_simulator
  DESTINATION lib/${PROJECT_NAME}
)

# 安装launch文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装config文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# 导出依赖
ament_export_dependencies(
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  image_transport
  tf2
  tf2_ros
  tf2_sensor_msgs
  nav2_msgs
  pcl_conversions
  visualization_msgs
  std_msgs
  pcl_msgs
)

# 添加测试
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

# 安装包配置
ament_package()