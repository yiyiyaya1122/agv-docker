#!/bin/bash

# AGV 多服务启动脚本
# 用法: bash launch_all_nodes.sh [build]
#
# 参数:
#   build    - 如果指定，会先执行 colcon build

set -e

COMPOSE_FILE="docker/docker-compose.yml"
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=========================================="
echo "AGV Perception, Control, Localization"
echo "Multi-service Launcher"
echo "=========================================="
echo "Project root: $PROJECT_ROOT"
echo ""

# 如果指定了 build 参数，先构建
if [ "$1" == "build" ]; then
    echo "[1/5] Building workspace..."
    docker compose -f "$COMPOSE_FILE" exec agv-perception bash -c \
        "cd /workspace && colcon build" || {
        echo "Build failed!"
        exit 1
    }
    echo "✓ Build completed"
    echo ""
fi

# 检查容器是否运行
echo "[2/5] Checking if containers are running..."
RUNNING=$(docker compose -f "$COMPOSE_FILE" ps --services --filter "status=running" 2>/dev/null | wc -l)
if [ "$RUNNING" -lt 3 ]; then
    echo "Not all containers are running. Starting..."
    docker compose -f "$COMPOSE_FILE" up -d
    sleep 2
fi
echo "✓ All containers are running"
echo ""

# 启动感知节点
echo "[3/5] Starting perception node (lidar_processor)..."
docker compose -f "$COMPOSE_FILE" exec -d agv-perception bash -c \
    "source /opt/ros/humble/setup.bash && \
     source /workspace/install/setup.bash && \
     ros2 run agv_perception lidar_processor" || {
    echo "Failed to start perception node"
    exit 1
}
echo "✓ Perception node started"
echo ""

# 启动控制节点
echo "[4/5] Starting control node (motor_controller)..."
docker compose -f "$COMPOSE_FILE" exec -d agv-control bash -c \
    "source /opt/ros/humble/setup.bash && \
     source /workspace/install/setup.bash && \
     ros2 run agv_control motor_controller" || {
    echo "Failed to start control node"
    exit 1
}
echo "✓ Control node started"
echo ""

# 启动定位节点
echo "[5/5] Starting localization node (slam_node)..."
docker compose -f "$COMPOSE_FILE" exec -d agv-localization bash -c \
    "source /opt/ros/humble/setup.bash && \
     source /workspace/install/setup.bash && \
     ros2 run agv_localization slam_node" || {
    echo "Failed to start localization node"
    exit 1
}
echo "✓ Localization node started"
echo ""

# 等待节点启动
sleep 2

# 显示节点状态
echo "=========================================="
echo "All nodes started! Current status:"
echo "=========================================="
docker compose -f "$COMPOSE_FILE" exec agv-perception bash -c \
    "source /opt/ros/humble/setup.bash && \
     source /workspace/install/setup.bash && \
     echo 'Running nodes:' && \
     ros2 node list && \
     echo '' && \
     echo 'Active topics:' && \
     ros2 topic list" || true

echo ""
echo "=========================================="
echo "To view logs:"
echo "  docker compose -f $COMPOSE_FILE logs -f agv-perception"
echo "  docker compose -f $COMPOSE_FILE logs -f agv-control"
echo "  docker compose -f $COMPOSE_FILE logs -f agv-localization"
echo ""
echo "To enter a container:"
echo "  docker compose -f $COMPOSE_FILE exec agv-perception bash"
echo ""
echo "To stop all nodes:"
echo "  docker compose -f $COMPOSE_FILE down"
echo "=========================================="
