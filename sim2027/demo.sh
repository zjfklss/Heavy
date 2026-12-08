#!/usr/bin/env bash
# One-shot L3 exchange demo: container -> full stack (with windows) -> task drive.
#
#   bash sim2027/demo.sh              # 复用已在跑的栈，跑一遍 A1..A5
#   bash sim2027/demo.sh --restart    # 重启栈后再跑
#   bash sim2027/demo.sh --q-deg 45   # 改 Q 手调角
#   bash sim2027/demo.sh --capture    # 顺便录屏到 _cap/live/（之后用 make_video.py 合成）
set -uo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$DIR/.." && pwd)"
C=rm_hkust_sim
REPO="$ROOT/ore_sim"
RESTART=0
CAPTURE=0
Q_DEG=30
while [ $# -gt 0 ]; do
  case "$1" in
    --restart) RESTART=1 ;;
    --capture) CAPTURE=1 ;;
    --q-deg) Q_DEG="$2"; shift ;;
    *) echo "unknown arg: $1"; exit 2 ;;
  esac
  shift
done

# 1) container (must use --ipc=host, otherwise MuJoCo MIT-SHM crashes)
if ! docker ps --format '{{.Names}}' | grep -qx "$C"; then
  echo "== starting container $C"
  xhost +SI:localuser:root >/dev/null
  docker run -d --rm --name "$C" --ipc=host --net=host \
    -e DISPLAY="${DISPLAY:-:1}" -e MUJOCO_GL=glfw \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw -v /dev/dri:/dev/dri \
    -v "$ROOT:/workspace/RM" \
    -v "$REPO:/workspace/ore_sim" \
    osrf/ros:humble-desktop sleep infinity >/dev/null
  sleep 1
fi

# 2) full stack with two windows (sim + perception overlay)
#    The simulator can die while the task/perception nodes keep running (closing the
#    MuJoCo window shuts down the launch, not the other nodes), so check the simulator.
running=$(docker exec "$C" bash -c "pgrep -f '[m]ujoco_engine/simulator|[a]rm_exchange_sim.launch.py' | wc -l" 2>/dev/null || echo 0)
if [ "$RESTART" = 1 ] || [ "${running:-0}" -eq 0 ]; then
  echo "== starting stack (MuJoCo window + perception window)"
  bash "$DIR/start_full_vis.sh"
fi

# 3) wait until the task node answers (perception only publishes while it sees a target,
#    so its status topic is silent when the module is parked in the station -- not an error)
wait_task() {
  ts=""
  for _ in $(seq 1 30); do
    ts=$(docker exec "$C" bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; timeout 3 ros2 topic echo --once /host/task_state 2>/dev/null | grep -v 'WARNING' | head -1")
    if [ -n "$ts" ]; then echo "   $ts"; return 0; fi
    sleep 2
  done
  return 1
}

echo "== waiting for task node"
if ! wait_task; then
  echo "== task node not answering, restarting stack"
  bash "$DIR/start_full_vis.sh"
  if ! wait_task; then
    echo "!! task node still not answering; see $DIR/host_vis.log"
    exit 1
  fi
fi

# 4) run the demo
#    A previous killed run may leave task_drive.py alive inside the container
#    (killing docker exec does not kill the container process) -- clear it first.
docker exec "$C" bash -c "pkill -9 -f task_drive.py" 2>/dev/null
CSV="/workspace/RM/sim2027/logs/demo_$(date +%H%M%S).csv"
DRIVELOG=/tmp/demo_drive.log
echo "== reset to IDLE"
docker exec "$C" bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; python3 /workspace/RM/sim2027/reset_task.py" 2>&1 | grep state
echo "== driving A1..A5 (q=$Q_DEG deg)"
if [ "$CAPTURE" = 1 ]; then
  FPS=4 Q_DEG="$Q_DEG" bash "$DIR/capture_live.sh" "$DIR/_cap/live" "$CSV"
else
  docker exec "$C" bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; python3 -u /workspace/RM/sim2027/task_drive.py --level 3 --q-deg $Q_DEG --csv $CSV" \
    > "$DRIVELOG" 2>&1
  sed 's/\x1b\[[0-9;]*m//g' "$DRIVELOG" | grep -vE '^\[INFO\]'
fi
echo "== csv: $(basename "$CSV")   (容器内 /workspace/RM/sim2027/logs/)"
