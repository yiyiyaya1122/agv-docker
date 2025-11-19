# AGV 感知、控制、定位多服务系统

本项目使用 Docker Compose 管理三个主要服务：感知（Perception）、控制（Control）、定位（Localization）。

## 📋 系统要求

- **Docker**: 版本 20.10 或更高
- **Docker Compose**: 版本 2.0 或更高
- **操作系统**: Linux (推荐 Ubuntu 20.04/22.04)
- **磁盘空间**: 至少 10GB 可用空间
- **内存**: 建议 4GB 或更多
- **X11 支持**: 如需运行 GUI 应用（如 RViz）

## 项目结构

```
agv-docker/
├── docker/
│   ├── docker-compose.yml      # 多服务编排配置
│   ├── Dockerfile              # ROS 2 基础镜像
│   └── entrypoint.sh           # 容器入口脚本
├── src/
│   ├── agv_perception/         # 感知 package (激光雷达、摄像头)
│   ├── agv_control/            # 控制 package (电机驱动、运动规划)
│   └── agv_localization/       # 定位 package (SLAM、里程计)
├── data/                       # 共享数据目录
├── config/                     # 共享配置目录
├── logs/                       # 日志目录
└── scripts/
    └── entrypoint.sh           # 容器入口脚本
```

## 快速开始

### 1. 构建 Docker 镜像（首次运行）

在项目根目录执行：

```bash
cd /home/midea/Desktop/Projects/agv-docker

# 构建所有服务的镜像
docker compose -f docker/docker-compose.yml build
```

**构建说明**：
- 首次构建需要 **10-20 分钟**（下载基础镜像和安装依赖）
- 后续构建使用缓存，约 **2-5 分钟**
- 如果构建失败，可以尝试：`docker compose -f docker/docker-compose.yml build --no-cache`

**或一步完成构建并启动**：
```bash
docker compose -f docker/docker-compose.yml up --build -d
```

### 2. 启动所有服务

```bash
docker compose -f docker/docker-compose.yml up -d
```

查看服务状态：
```bash
docker compose -f docker/docker-compose.yml ps
```

### 3. 构建 ROS 2 工作区（初次运行）

**重要说明**：每个容器只挂载了对应的一个 package 源码，但所有容器共享同一个构建产物目录（`/workspace/install`）。

因此，需要在**每个容器内分别编译对应的 package**：

#### 编译感知服务
```bash
docker compose -f docker/docker-compose.yml exec agv-perception bash -c \
  "cd /workspace && source /opt/ros/humble/setup.bash && colcon build"
```

#### 编译控制服务
```bash
docker compose -f docker/docker-compose.yml exec agv-control bash -c \
  "cd /workspace && source /opt/ros/humble/setup.bash && colcon build"
```

#### 编译定位服务
```bash
docker compose -f docker/docker-compose.yml exec agv-localization bash -c \
  "cd /workspace && source /opt/ros/humble/setup.bash && colcon build"
```

**或者**，进入每个容器手动编译：

```bash
# 进入容器
docker compose -f docker/docker-compose.yml exec agv-perception bash

# 容器内执行
cd /workspace
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

**注意**：由于所有容器共享 `/workspace/install` volume，在一个容器内编译后，其他容器也能使用这些构建产物。

### 4. 在各服务容器中启动节点

#### 启动感知节点（激光雷达处理）
```bash
docker compose -f docker/docker-compose.yml exec agv-perception bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 run agv_perception lidar_processor"
```

#### 启动控制节点（电机驱动）
```bash
docker compose -f docker/docker-compose.yml exec agv-control bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 run agv_control motor_controller"
```

#### 启动定位节点（SLAM）
```bash
docker compose -f docker/docker-compose.yml exec agv-localization bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 run agv_localization slam_node"
```

或启动里程计节点：
```bash
docker compose -f docker/docker-compose.yml exec agv-localization bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 run agv_localization odometry_node"
```

### 5. 检查 ROS 节点和 Topic

```bash
# 进入任意容器查看节点列表
docker compose -f docker/docker-compose.yml exec agv-perception bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 node list"

# 查看所有 topic
docker compose -f docker/docker-compose.yml exec agv-perception bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 topic list"

# 实时监听某个 topic（例如激光雷达点云）
docker compose -f docker/docker-compose.yml exec agv-perception bash -c \
  "source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash && \
   ros2 topic echo /lidar/cloud"
```

## 各服务说明

### 服务概览

| 服务 | 容器名 | 主要节点 | 功能 |
|------|--------|---------|------|
| agv-perception | agv-perception-dev | lidar_processor | 激光雷达处理 |
| agv-control | agv-control-dev | motor_controller | 电机驱动 |
| agv-localization | agv-localization-dev | slam_node | SLAM 定位 |

### agv-perception（感知服务）
**可执行文件**: `lidar_processor`

**功能**:
- 处理激光雷达（LiDAR）点云数据
- 发布处理后的点云到 `/lidar/cloud` topic
- 订阅摄像头图像流

**主要 Topic/Service**:
- 发布: `/lidar/cloud` (sensor_msgs/PointCloud2)
- 订阅: `/camera/image` (sensor_msgs/Image)

### agv-control（控制服务）
**可执行文件**: `motor_controller`, `motion_planner`

**功能**:
- 电机驱动控制
- 接收速度指令 (`cmd_vel`) 转换为电机指令
- 运动规划（生成目标速度）

**主要 Topic/Service**:
- 订阅: `cmd_vel` (geometry_msgs/Twist)
- 发布: `left_wheel_cmd`, `right_wheel_cmd` (std_msgs/Float32)

### agv-localization（定位服务）
**可执行文件**: `slam_node`, `odometry_node`

**功能**:
- SLAM（同步定位与地图构建）
- 里程计估计
- 传感器融合（激光雷达 + IMU/里程计）

**主要 Topic/Service**:
- 订阅: `/lidar/cloud` (sensor_msgs/PointCloud2), `odom` (nav_msgs/Odometry)
- 发布: `slam_pose` (nav_msgs/Odometry)
- 广播: tf (map -> base_link, odom -> base_link)

## 快速命令参考

### 启动/停止服务

```bash
# 启动所有服务
docker compose -f docker/docker-compose.yml up -d

# 启动单个服务
docker compose -f docker/docker-compose.yml up -d agv-perception

# 停止所有服务
docker compose -f docker/docker-compose.yml down

# 重启单个服务
docker compose -f docker/docker-compose.yml restart agv-control
```

### 进入容器

```bash
docker compose -f docker/docker-compose.yml exec agv-perception bash
docker compose -f docker/docker-compose.yml exec agv-control bash
docker compose -f docker/docker-compose.yml exec agv-localization bash
```

### 构建和运行节点

```bash
# 在容器内构建工作区（每个容器只编译对应的 package）
cd /workspace
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash

# 启动节点
ros2 run agv_perception lidar_processor    # 在 agv-perception 容器内
ros2 run agv_control motor_controller        # 在 agv-control 容器内
ros2 run agv_localization slam_node        # 在 agv-localization 容器内
```

**注意**：每个容器只包含对应 package 的源码，但所有容器共享构建产物。

### 监控和调试

```bash
# 查看节点列表
ros2 node list

# 查看 topic 列表
ros2 topic list

# 监听 topic
ros2 topic echo /lidar/cloud
```

## 常用命令

### 查看服务日志

```bash
# 查看单个服务日志
docker compose -f docker/docker-compose.yml logs -f agv-perception

# 查看所有服务日志
docker compose -f docker/docker-compose.yml logs -f

# 查看最后 50 行
docker compose -f docker/docker-compose.yml logs --tail=50 agv-perception
```

### 进入容器交互式 shell

```bash
docker compose -f docker/docker-compose.yml exec agv-perception bash
docker compose -f docker/docker-compose.yml exec agv-control bash
docker compose -f docker/docker-compose.yml exec agv-localization bash
```

### 停止和重启服务

```bash
# 停止单个服务
docker compose -f docker/docker-compose.yml stop agv-perception

# 重启单个服务
docker compose -f docker/docker-compose.yml restart agv-control

# 停止所有服务
docker compose -f docker/docker-compose.yml down

# 停止并删除 volume（谨慎：会丢失数据）
docker compose -f docker/docker-compose.yml down -v
```

### 重新构建镜像

```bash
# 只构建镜像（不启动）
docker compose -f docker/docker-compose.yml build

# 构建并启动
docker compose -f docker/docker-compose.yml up --build -d

# 强制重新构建（不使用缓存）
docker compose -f docker/docker-compose.yml build --no-cache

# 重建后重启所有服务
docker compose -f docker/docker-compose.yml up --build --force-recreate -d
```

### 镜像管理

```bash
# 查看构建的镜像
docker images | grep agv

# 删除未使用的镜像
docker system prune -a

# 查看镜像大小
docker system df
```

## 服务间通信示例

### ROS 2 Topic 连接图

```
感知服务 ──> /lidar/cloud ──> 定位服务
            ↓
        地图和位姿信息
            ↓
      控制服务获取目标运动
            ↓
        生成 /cmd_vel
            ↓
        电机执行
```

### 通过 ROS 2 Topic

所有服务都运行在同一个主机网络中（`network_mode: host`），并使用相同的 `ROS_DOMAIN_ID=42`，因此可以直接通信：

**示例工作流**:
1. `agv-perception` 节点发布激光雷达点云到 `/lidar/cloud`
2. `agv-localization` 的 `slam_node` 订阅 `/lidar/cloud` 进行 SLAM
3. `slam_node` 发布定位结果到 `slam_pose`
4. `agv-control` 的 `motor_controller` 订阅 `cmd_vel` 控制电机
5. `motion_planner` 生成运动指令，发布到 `cmd_vel`

### 通过共享 Volume

所有服务共用 `/workspace/data` 目录，可以通过文件交互：

```bash
# 在感知容器中写入结果
echo "sensor_data: $(date)" > /workspace/data/sensor_readings.txt

# 在其他容器中读取
cat /workspace/data/sensor_readings.txt
```

## 关键路径

### 宿主机路径
- 源码：`src/agv_perception/`, `src/agv_control/`, `src/agv_localization/`
- 数据目录：`data/` （映射到所有容器）
- 配置文件：`config/` （映射到所有容器）
- 日志：`logs/` （映射到所有容器）
- 脚本：`scripts/` （包含启动脚本）

### 容器内路径
- 工作空间：`/workspace`
- 源码：`/workspace/src/agv_xxx`
- 构建产物：`/workspace/install/` （共享 volume：`agv-ros-install`）
- 数据：`/workspace/data` （共享 volume：`agv-workspace-data`）
- 日志：`/workspace/logs`
- 配置：`/workspace/config`

## 配置管理

参数通过 YAML 配置文件管理，位于 `config/` 目录：

```bash
ls -la config/
# perception_config.yaml
# control_config.yaml
# localization_config.yaml
```

启动节点时可以通过命令行参数或配置文件加载参数：

```bash
ros2 run agv_control motor_controller --ros-args -p max_velocity:=2.0
```

## 故障排查

### 问题：节点找不到（executable not found）

**症状**：运行 `ros2 run` 时提示找不到可执行文件

**解决方案**：
1. 确认对应的 package 已在对应容器内构建：
   - `agv_perception` 需要在 `agv-perception` 容器内编译
   - `agv_control` 需要在 `agv-control` 容器内编译
   - `agv_localization` 需要在 `agv-localization` 容器内编译
2. 确认已 source 环境：`source /opt/ros/humble/setup.bash && source /workspace/install/setup.bash`
3. 检查可执行文件是否存在：`ls /workspace/install/lib/agv_xxx/`
4. 确认在正确的容器中运行节点

### 问题：Topic 不互通

**症状**：节点无法接收到其他节点发布的消息

**解决方案**：
1. 检查 `ROS_DOMAIN_ID` 是否一致（应该都是 42）
2. 检查节点是否正确启动：`ros2 node list`
3. 验证 Topic 是否发布：`ros2 topic list`
4. 确认所有容器使用 `network_mode: host`
5. 检查防火墙设置

### 问题：容器无法访问设备（硬件）

**症状**：无法访问 USB 设备、串口等硬件

**解决方案**：
1. 确认容器运行时使用了 `privileged: true`
2. 检查 `/dev` 挂载：`ls /dev | grep -E 'ttyUSB|video'`
3. 调整设备权限（宿主机）：`sudo chmod 666 /dev/ttyUSB0`
4. 确认设备在宿主机上可访问

### 问题：GUI 应用无法显示

**症状**：RViz 或其他 GUI 应用无法打开

**解决方案**：
1. 在宿主机运行：`xhost +local:root`
2. 确认 `DISPLAY` 环境变量设置正确：`echo $DISPLAY`
3. 检查 X11 socket 映射：`ls -la /tmp/.X11-unix`
4. 确认容器中设置了 `DISPLAY=${DISPLAY}` 环境变量

### 问题：镜像构建失败

**症状**：`docker compose build` 失败

**解决方案**：
1. 检查网络连接（需要下载基础镜像和依赖）
2. 使用 `--no-cache` 重新构建：`docker compose -f docker/docker-compose.yml build --no-cache`
3. 检查 Dockerfile 中的 COPY 路径是否正确
4. 确认在项目根目录执行构建命令
5. 检查磁盘空间：`df -h`

### 问题：COPY 路径错误

**症状**：构建时提示 `COPY failed: file not found in build context`

**解决方案**：
1. 确认在项目根目录执行构建命令
2. 检查 `docker-compose.yml` 中 `context: ..` 设置
3. Dockerfile 中的路径应相对于构建上下文（项目根目录）
4. 如果 Dockerfile 中有 `COPY ../scripts/entrypoint.sh`，应改为 `COPY scripts/entrypoint.sh`

### 问题：磁盘空间不足

**症状**：构建或运行时提示磁盘空间不足

**解决方案**：
1. 检查磁盘空间：`df -h`
2. 清理未使用的 Docker 资源：`docker system prune -a`
3. 删除未使用的镜像：`docker image prune -a`
4. 清理构建缓存：`docker builder prune`

## 开发工作流

### 修改源码

1. 在宿主机上编辑 `src/` 目录下的源代码
2. 进入对应的容器（例如修改 agv_perception 则进入 agv-perception 容器）：
   ```bash
   docker compose -f docker/docker-compose.yml exec agv-perception bash
   ```
3. 重新构建：`cd /workspace && source /opt/ros/humble/setup.bash && colcon build`
4. Source 环境：`source install/setup.bash`
5. 重启节点

**注意**：
- 由于使用了 volume 映射，代码修改会立即在容器内可见，无需重建镜像
- 每个容器只包含对应 package 的源码，修改哪个 package 就在对应的容器内编译
- 构建产物共享，编译后的可执行文件在所有容器中都可使用

### 添加新节点

1. 在相应的 package 目录下添加源文件
2. 更新 `CMakeLists.txt` 和 `package.xml`
3. 在容器内执行 `colcon build`
4. Source 环境后运行新节点

### 调试技巧

- 使用 `ros2 topic echo <topic_name>` 查看消息
- 使用 `ros2 node list` 和 `ros2 topic list` 检查节点和话题
- 查看容器日志：`docker compose -f docker/docker-compose.yml logs -f <service_name>`
- 使用 RViz 可视化（需要 X11 支持）

## 下一步

1. **集成实际硬件**：修改节点代码以调用实际的硬件驱动
2. **性能优化**：使用 launch 文件、配置文件参数化、日志等级调整
3. **添加更多功能**：扩展感知、控制、定位功能
4. **部署优化**：考虑使用多阶段构建减小镜像大小

## 参考资源

- [ROS 2 官方文档](https://docs.ros.org/en/humble/)
- [Docker Compose 文档](https://docs.docker.com/compose/)
- [PCL（点云库）](https://pointclouds.org/)

