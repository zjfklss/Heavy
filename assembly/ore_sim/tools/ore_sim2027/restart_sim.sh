#!/usr/bin/env bash
# Restart the sim inside the rm_hkust_sim container with a given sim yaml.
#
#   ./restart_sim.sh /workspace/RM/sim2027/ore_headless.yaml [gimbal_yaw]
#
# Notes: pkill -f would kill this script's own host shell, so only PIDs inside
# the container are collected (pgrep excludes itself).  Gimbal yaw is
# re-published after start-up because the operator plugin boots with yaw=0.
set -euo pipefail

YAML="${1:?usage: restart_sim.sh <sim yaml> [gimbal_yaw]}"
YAW="${2:-0.0}"
LOG=/workspace/RM/sim2027/sweep_sim.log
PATTERN='arm_exchange_sim.launch.py|mujoco_engine/simulator|ros2 launch arm_exchange'

for _ in 1 2 3; do
  pids=$(docker exec rm_hkust_sim bash -c "pgrep -f '$PATTERN' || true" | tr '\n' ' ')
  if [ -z "${pids// /}" ]; then break; fi
  echo "killing: $pids"
  docker exec rm_hkust_sim bash -c "kill -9 $pids || true"
  sleep 1
done

docker exec -d rm_hkust_sim bash -lc "source /opt/ros/humble/setup.bash; source /workspace/ore_sim/ore_sim/hkust_runtime/install_all/setup.bash; export PYTHONPATH=/workspace/RM/sim2027/pylib:\$PYTHONPATH; export DISPLAY=:1; export MUJOCO_GL=glfw; cd /workspace/ore_sim/ore_sim/hkust_runtime && ros2 launch arm_exchange_sim arm_exchange_sim.launch.py sim_config_path:=$YAML > $LOG 2>&1"

for _ in $(seq 1 60); do
  if grep -q "Published first camera frame" "$LOG" 2>/dev/null; then
    grep "Published first camera frame" "$LOG" | tail -1
    break
  fi
  sleep 1
done

docker exec rm_hkust_sim bash -lc "source /opt/ros/humble/setup.bash; source /workspace/ore_sim/ore_sim/hkust_runtime/install_all/setup.bash; export PYTHONPATH=/workspace/RM/sim2027/pylib:\$PYTHONPATH; export DISPLAY=:1; cd /workspace/ore_sim/ore_sim/hkust_runtime && python3 -u /workspace/RM/sim2027/gimbal_aim.py --yaw $YAW --pitch 0.0" 2>/dev/null | grep "yaw=" || echo "gimbal aim failed"
