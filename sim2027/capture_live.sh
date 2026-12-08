#!/usr/bin/env bash
# Capture the MuJoCo window while task_drive.py runs the L3 demo.
# Usage: capture_live.sh <outdir> <csv-name>
set -uo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${1:-$DIR/_cap/live}"
CSV="${2:-/workspace/RM/sim2027/logs/demo_live.csv}"
C=rm_hkust_sim
FPS="${FPS:-4}"

rm -rf "$OUT"; mkdir -p "$OUT"

WID=$(DISPLAY="${DISPLAY:-:1}" xwininfo -root -tree | grep '"MuJoCo Arm Exchange Sim": ("MuJoCo' | awk '{print $1}')
if [ -z "$WID" ]; then echo "no mujoco window"; exit 1; fi
echo "window=$WID"

docker exec rm_hkust_sim bash -lc "source /opt/ros/humble/setup.bash; source /workspace/RM/sim2027/env.sh; python3 /workspace/RM/sim2027/task_drive.py --level 3 --q-deg ${Q_DEG:-30} --csv $CSV" \
  > /tmp/drive_live.log 2>&1 &
DRIVE_PID=$!

sleep 1
i=0
while kill -0 "$DRIVE_PID" 2>/dev/null; do
  i=$((i+1))
  DISPLAY="${DISPLAY:-:1}" xwd -id "$WID" -silent -out "$OUT/f$(printf %04d $i).xwd" 2>/dev/null
  python3 -c "import time,sys; time.sleep(1.0/$FPS)"
done
# tail: a few frames after the driver exits (Q hold)
for j in $(seq 1 $FPS); do
  i=$((i+1)); DISPLAY="${DISPLAY:-:1}" xwd -id "$WID" -silent -out "$OUT/f$(printf %04d $i).xwd" 2>/dev/null
  python3 -c "import time; time.sleep(1.0/$FPS)"
done

echo "frames=$i"
wait "$DRIVE_PID" || true
echo "drive log tail:"; tail -8 /tmp/drive_live.log
