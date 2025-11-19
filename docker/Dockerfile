FROM ros:humble-ros-base-jammy

# 设置工作目录
WORKDIR /workspace

# 安装必要的工具和依赖
RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    wget \
    curl \
    python3-pip \
    python3-rosdep \
    python3-colcon-common-extensions \
    libopencv-dev \
    libeigen3-dev \
    libpcl-dev \
    libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*

# 更新rosdep
RUN rosdep update || true

# 安装ROS2包
RUN apt-get update && apt-get install -y \
    ros-humble-vision-opencv \
    ros-humble-pcl-ros \
    ros-humble-tf2 \
    ros-humble-tf2-ros \
    ros-humble-nav2-msgs \
    ros-humble-sensor-msgs \
    ros-humble-geometry-msgs \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
# 创建colcon工作空间
RUN mkdir -p /workspace/src

# 设置环境变量
ENV ROS_DOMAIN_ID=42
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# 设置入口点脚本
COPY ../scripts/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]