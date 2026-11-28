#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$PROJECT_ROOT/src/warehouse_mission_manager/config/project.yaml"
BUILD_ONLY=false
while (($#)); do
  case "$1" in
    --config)
      if (($# < 2)); then echo "--config 后需要 YAML 路径" >&2; exit 2; fi
      CONFIG="$(realpath -- "$2")"; shift 2 ;;
    --build-only) BUILD_ONLY=true; shift ;;
    -h|--help)
      echo "用法：./start.sh [--config YAML路径] [--build-only]"; exit 0 ;;
    *) echo "未知参数：$1" >&2; exit 2 ;;
  esac
done
if [[ ! -f "$CONFIG" ]]; then echo "配置文件不存在：$CONFIG" >&2; exit 1; fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "未找到 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble。" >&2; exit 1
fi
cd "$PROJECT_ROOT"
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID="$(/usr/bin/python3 -c 'import sys,yaml; d=yaml.safe_load(open(sys.argv[1])); v=d["project"]["domain_id"]; assert type(v) is int and 0 <= v <= 232, "domain_id 必须为0..232整数"; print(v)' "$CONFIG")"
export ROS_DOMAIN_ID
export ROS_LOCALHOST_ONLY=1
RUN_LOG="$PROJECT_ROOT/logs/$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$RUN_LOG/ros"
export ROS_LOG_DIR="$RUN_LOG/ros"
exec > >(tee -ai "$RUN_LOG/console.log") 2>&1
echo "项目：$PROJECT_ROOT"
echo "配置：$CONFIG"
echo "日志：$RUN_LOG"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
colcon build --base-paths src --packages-up-to warehouse_mission_manager \
  --symlink-install --parallel-workers 2 --event-handlers console_direct+
source "$PROJECT_ROOT/install/setup.bash"
if "$BUILD_ONLY"; then echo "构建完成。"; exit 0; fi
exec ros2 launch warehouse_mission_manager project.launch.py \
  "config_file:=$CONFIG" "project_root:=$PROJECT_ROOT"
