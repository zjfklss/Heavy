#!/usr/bin/env bash
# Start the full host stack (sim + perception + planning + task) WITH two windows:
#   - MuJoCo 3D window (enable_visualization: true in the yaml)
#   - OpenCV perception overlay window (camera_view:=true)
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
YAML="${1:-/workspace/RM/sim2027/ore_vis.yaml}"
LOG="${2:-/workspace/RM/sim2027/host_vis.log}"
HOSTLOG="$DIR/host_vis.log"   # host view of the same log
C=rm_hkust_sim
PATTERN='arm_exchange_sim.launch.py|mujoco_engine/simulator|ros2 launch arm_exchange|perception_node|planning_node|task_node'

for _ in 1 2 3; do
  pids=$(docker exec "$C" bash -c "pgrep -f '$PATTERN' || true" | tr '\n' ' ')
  [ -z "${pids// /}" ] && break
  echo "killing: $pids"
  docker exec "$C" bash -c "kill -9 $pids || true"
  sleep 1
done

docker exec -d "$C" bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; cd /workspace/ore_sim/ore_sim/hkust_runtime && ros2 launch arm_exchange_host sim_host.launch.py enable_perception:=true camera_view:=true sim_config_path:=$YAML > $LOG 2>&1"

for _ in $(seq 1 90); do
  if grep -q "Published first camera frame" "$HOSTLOG" 2>/dev/null; then
    grep "Published first camera frame" "$HOSTLOG" | tail -1
    break
  fi
  sleep 1
done
grep -E "perception warmup|state=" "$HOSTLOG" | tail -3 || true
