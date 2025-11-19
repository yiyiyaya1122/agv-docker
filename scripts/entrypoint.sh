#!/bin/bash

# 设置ROS2环境
source /opt/ros/humble/setup.bash

# 如果工作空间已构建，则source它
if [ -f "/workspace/install/setup.bash" ]; then
    source /workspace/install/setup.bash
fi

# 设置显示（用于GUI应用）
if [ -n "$DISPLAY" ]; then
    echo "Display is set to: $DISPLAY"
fi

# 执行命令
exec "$@"