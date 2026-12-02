#!/bin/bash
# RM 飞镖视觉看门狗：拉起 launch，并按"心跳"而不是"进程在不在"判断是否要重启。
#
# 判活（任一失败即重启整套）：
#   1. ros2 node list（timeout 5，--no-daemon：不依赖 ros2 daemon，daemon 挂了也不会卡死）
#      失败再用 pgrep -x <可执行名> 兜底
#   2. /dart_aim/heartbeat（dart_aim_node 执行器线程每 200ms 发一帧 std_msgs/Header）
#      3s 收不到 => 执行器卡死（例如以前相机参数同步 wait_for 阻塞的那种情况），重启
#   3. /image_raw/jpeg 3s 收不到 => 相机/出流卡死，重启
# 停止：launch 用 setsid 自成进程组，先 SIGINT 整组，最多等 8s，仍活则 SIGKILL，
#       确认退出后才重新 bringup（否则旧 hik_camera 还握着相机，新节点 open 失败再重启一轮）。
#
# 环境变量：TIMEOUT(轮询秒,默认5) LAUNCH_FILE OUTPUT_FILE BAG_DIR WORKSPACE_DIR DART_CONFIG_DIR
#   MONITORED_NODES / MONITORED_EXES：空格分隔的节点名/可执行名列表，可覆盖默认单相机配置。
#   双相机示例：
#     MONITORED_NODES="dart_aim_node dart_aim_wide hik_camera /wide/hik_camera_wide"
#     MONITORED_EXES="dart_aim_node dart_aim_node hik_camera_node hik_camera_node"
#   节点名既可写短名（hik_camera_wide），也可写 FQN（/wide/hik_camera_wide）。

TIMEOUT=${TIMEOUT:-5}
# 心跳/图像流检查：连续 HB_MISS_MAX 次失败才重启，超时 HB_TIMEOUT 秒。
# 单次失败可能只是 DDS 发现抖动（如雷达栈重启风暴）把 ros2 CLI 拖慢，不该误杀整套。
HB_MISS_MAX=${HB_MISS_MAX:-2}
HB_TIMEOUT=${HB_TIMEOUT:-5}
HB_MISS=0
JPEG_MISS=0
# 节点缺失也要连续 NODE_MISS_MAX 次才重启：启动阶段 launch 逐个拉起节点，
# 单次查不到可能只是还没 spawn，不该误杀（实测启动期误重启过）。
NODE_MISS_MAX=${NODE_MISS_MAX:-2}
NODE_MISS=0
# 启动宽限期：整套（6 节点 + 模型加载）冷启动可达 15s+，期间不做判活
STARTUP_GRACE=${STARTUP_GRACE:-20}
# 判活话题可覆盖：unified 架构下长焦话题在 /tele/ 命名空间（drop-in 设置）；
# 默认值保持单相机 legacy 启动（start/dual.launch）行为不变。
HEARTBEAT_TOPIC=${HEARTBEAT_TOPIC:-/dart_aim/heartbeat}
IMAGE_ALIVE_TOPIC=${IMAGE_ALIVE_TOPIC:-/image_raw/jpeg}
# 默认值保持单相机行为不变；只有显式设置环境变量时才覆盖。
if [[ -n "${MONITORED_NODES:-}" ]]; then
  IFS=' ' read -r -a MONITORED_NODES <<< "${MONITORED_NODES}"
else
  MONITORED_NODES=("dart_aim_node" "hik_camera")
fi
if [[ -n "${MONITORED_EXES:-}" ]]; then
  IFS=' ' read -r -a MONITORED_EXES <<< "${MONITORED_EXES}"
else
  MONITORED_EXES=("dart_aim_node" "hik_camera_node")
fi
LAUNCH_FILE=${LAUNCH_FILE:-"yq_dart_aim start.launch.py"}
STOP_WAIT_SECS=${STOP_WAIT_SECS:-8}

USER_NAME="${SUDO_USER:-$(whoami)}"
HOME_DIR=$(eval echo "~$USER_NAME")
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ -n "${WORKSPACE_DIR:-}" && -f "${WORKSPACE_DIR}/install/setup.bash" ]]; then
  WORKING_DIR="$WORKSPACE_DIR"
elif [[ -f "$SCRIPT_DIR/../../install/setup.bash" ]]; then
  WORKING_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
elif [[ -f "$HOME_DIR/dart_ws_on/install/setup.bash" ]]; then
  WORKING_DIR="$HOME_DIR/dart_ws_on"
else
  echo "[watchdog] Cannot locate ROS2 workspace (missing install/setup.bash)."
  exit 1
fi

OUTPUT_FILE="${OUTPUT_FILE:-$WORKING_DIR/screen.output}"
BAG_DIR=${BAG_DIR:-"$WORKING_DIR/bag_records/debug_record"}
LOG_FILE="/tmp/rm_watchdog.log"

# 运行时配置目录（调参 SAVE 的产物），launch 会自动叠加；目录不存在就建一个空的
export DART_CONFIG_DIR="${DART_CONFIG_DIR:-$WORKING_DIR/config_runtime}"
mkdir -p "$DART_CONFIG_DIR/presets" 2>/dev/null || true

log() {
  echo "[$(date '+%Y-%m-%d %H:%M:%S')] $*" | tee -a "$LOG_FILE"
}

rmw="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export RMW_IMPLEMENTATION="$rmw"
export ROS_HOSTNAME=$(hostname)
export ROS_HOME=${ROS_HOME:=$HOME_DIR/.ros}
export ROS_LOG_DIR="/tmp"

source /opt/ros/humble/setup.bash || { log "ERROR: failed to source humble setup"; exit 1; }
source "$WORKING_DIR/install/setup.bash" || { log "ERROR: failed to source workspace setup"; exit 1; }

# 可选额外 overlay（冒号分隔的 setup.bash 路径列表）：如雷达工作区，
# 让 foxglove 能内省 livox_ros_driver2 等自定义消息；未设置或路径不存在则跳过。
if [[ -n "${ROS_EXTRA_OVERLAYS:-}" ]]; then
  IFS=':' read -r -a _overlays <<< "${ROS_EXTRA_OVERLAYS}"
  for _ov in "${_overlays[@]}"; do
    [[ -f "$_ov" ]] && source "$_ov"
  done
fi

LAUNCH_PID=""

function bringup() {
  source /opt/ros/humble/setup.bash || true
  source "$WORKING_DIR/install/setup.bash" || true
  # setsid：让 ros2 launch 自成进程组，stop_stack 可以整组发信号（launch + 两个节点）。
  # 以前只对 launch 本身发信号再 sleep 2 就不管了，节点没退干净时新相机节点 open 失败。
  setsid nohup ros2 launch $LAUNCH_FILE > "$OUTPUT_FILE" 2>&1 &
  LAUNCH_PID=$!
  log "launch started (pid $LAUNCH_PID, pgid $(launch_pgid))"
}

launch_pgid() {
  # setsid 之后进程组号 == 子进程 pid；若 setsid 失败退化为同组，取 ps 的 pgid
  ps -o pgid= -p "$LAUNCH_PID" 2>/dev/null | tr -d ' '
}

function stop_stack() {
  log "stopping stack"
  if [ -n "${LAUNCH_PID:-}" ] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    local pgid
    pgid=$(launch_pgid)
    if [ -n "$pgid" ] && [ "$pgid" != "$$" ] && [ "$pgid" != "$(ps -o pgid= -p $$ | tr -d ' ')" ]; then
      kill -INT -- "-$pgid" 2>/dev/null || true
      # 等整组退出，最多 STOP_WAIT_SECS 秒
      local waited=0
      while kill -0 "$LAUNCH_PID" 2>/dev/null && [ $waited -lt $STOP_WAIT_SECS ]; do
        sleep 1
        waited=$((waited + 1))
      done
      if kill -0 "$LAUNCH_PID" 2>/dev/null; then
        log "stack did not exit in ${STOP_WAIT_SECS}s, sending SIGKILL to pgid $pgid"
        kill -KILL -- "-$pgid" 2>/dev/null || true
        sleep 1
      fi
    else
      # 拿不到独立进程组（极端情况）：退化为只杀 launch 本进程
      kill -INT "$LAUNCH_PID" 2>/dev/null || true
      sleep 2
      kill -TERM "$LAUNCH_PID" 2>/dev/null || true
    fi
  fi
  LAUNCH_PID=""
  # 兜底：确认两个节点可执行文件都不在了（launch 异常退出留下的孤儿）
  local exe
  for exe in "${MONITORED_EXES[@]}"; do
    pkill -x "$exe" 2>/dev/null || true
  done
  sleep 1
}

function restart() {
  log "restarting full stack"
  stop_stack
  # daemon 只在重启时刷一次（ros2 CLI 的发现缓存；用 --no-daemon 后其实可省，留着兜底）
  ros2 daemon stop >/dev/null 2>&1 || true
  ros2 daemon start >/dev/null 2>&1 || true
  bringup
  sleep "$TIMEOUT"
  sleep "$TIMEOUT"
}

# 节点是否在线：先问 ROS 图（不依赖 daemon，5s 超时），再用进程名兜底
function is_node_running() {
  local node_name="$1"
  local exe_name="$2"
  # (^|/)name$ 同时匹配根节点 /hik_camera 和带命名空间的 /wide/hik_camera_wide；
  # 若传入的就是 FQN（/wide/hik_camera_wide），字面量也能命中。
  if timeout 5 ros2 node list --no-daemon 2>/dev/null | grep -Eq "(^|/)${node_name}$"; then
    return 0
  fi
  # 注意：内核 comm 名截断到 15 字符（dart_fusion_node → dart_fusion_nod），
  # pgrep -x 必须用截断后的名字，否则兜底永远不命中。
  if [ -n "$exe_name" ] && pgrep -x "${exe_name:0:15}" >/dev/null 2>&1; then
    echo "    (ros2 node list unavailable, but process $exe_name exists)"
    return 0
  fi
  return 1
}

# 话题在 seconds 秒内是否有新消息（用 --no-daemon，避免 daemon 挂了把这里卡死）
function topic_alive() {
  local topic="$1"
  local seconds="${2:-3}"
  timeout "$seconds" ros2 topic echo --once --no-daemon "$topic" >/dev/null 2>&1
}

function check_stack() {
  local i=0
  local node exe missing=""
  for node in "${MONITORED_NODES[@]}"; do
    exe="${MONITORED_EXES[$i]}"
    echo "- Check $node"
    if is_node_running "$node" "$exe"; then
      echo "    $node is running"
    else
      missing="$missing $node"
    fi
    i=$((i + 1))
  done
  if [ -n "$missing" ]; then
    NODE_MISS=$((NODE_MISS + 1))
    if [ "$NODE_MISS" -ge "$NODE_MISS_MAX" ]; then
      log "WARN: nodes missing x$NODE_MISS:$missing, restarting all nodes"
      restart
      NODE_MISS=0
      HB_MISS=0
      JPEG_MISS=0
      return
    fi
    log "WARN: nodes missing ($NODE_MISS/$NODE_MISS_MAX):$missing, retry next cycle"
    return
  fi
  NODE_MISS=0

  echo "- Check heartbeat"
  if topic_alive "$HEARTBEAT_TOPIC" "$HB_TIMEOUT"; then
    HB_MISS=0
  else
    HB_MISS=$((HB_MISS + 1))
    if [ "$HB_MISS" -ge "$HB_MISS_MAX" ]; then
      log "WARN: $HEARTBEAT_TOPIC lost x$HB_MISS (executor stuck?), restarting all nodes"
      restart
      HB_MISS=0
      JPEG_MISS=0
      return
    fi
    log "WARN: $HEARTBEAT_TOPIC missed ($HB_MISS/$HB_MISS_MAX), retry next cycle"
  fi
  if topic_alive "$IMAGE_ALIVE_TOPIC" "$HB_TIMEOUT"; then
    JPEG_MISS=0
  else
    JPEG_MISS=$((JPEG_MISS + 1))
    if [ "$JPEG_MISS" -ge "$HB_MISS_MAX" ]; then
      log "WARN: $IMAGE_ALIVE_TOPIC lost x$JPEG_MISS (camera stuck?), restarting all nodes"
      restart
      HB_MISS=0
      JPEG_MISS=0
      return
    fi
    log "WARN: $IMAGE_ALIVE_TOPIC missed ($JPEG_MISS/$HB_MISS_MAX), retry next cycle"
  fi
}

trap 'log "watchdog exiting (signal received)"; stop_stack; exit 0' SIGTERM SIGINT

log "watchdog starting (workspace=$WORKING_DIR, DART_CONFIG_DIR=$DART_CONFIG_DIR)"
bringup
sleep "$STARTUP_GRACE"

while true; do
  check_stack
  sleep "$TIMEOUT"
done
