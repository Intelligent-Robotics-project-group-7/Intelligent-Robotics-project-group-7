#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ "${1:-}" != --container ]]; then
  source "$root/scripts/container_common.sh"
  tb4_check_image
  tb4_check_perception
  exec docker run "${tb4_docker_args[@]}" --network none "$TB4_IMAGE" \
    bash /workspace/scripts/run_phase6_follow.sh --container
fi

set +u
source /opt/ros/jazzy/setup.bash
source /workspace/research_ws/install/setup.bash
set -u
export GZ_PARTITION=tb4_research_phase3_person_2m
export GZ_IP=127.0.0.1 LP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONUNBUFFERED=1
cd /workspace
out=/workspace/downloads/phase6
mkdir -p "$out"
if [[ -z "${DISPLAY:-}" ]]; then
  exec xvfb-run -a -e "$out/xvfb.log" -s '-screen 0 1280x720x24 -nolisten tcp' \
    bash /workspace/scripts/run_phase6_follow.sh --container
fi
if [[ -f "$out/follow_report.json" ]]; then
  mv -f "$out/follow_report.json" "$out/previous_follow_report.json"
fi
python3 scripts/person_models.py path yolo26s
python3 scripts/prepare_follow_sim.py
ros2 launch /workspace/launch/person_detection_eval.launch.py \
  phase:=3 case:=person_2m model:=yolo26s tracking:=true follow_sim:=true \
  > "$out/simulation.log" 2>&1 &
sim_pid=$!
bag="$out/bag_$(date -u +%Y%m%dT%H%M%S)_$$"
ros2 bag record --output "$bag" --storage mcap \
  --topics /phase6/status /phase6/sim_cmd_vel /goal_update /perception/people/tracks /odom \
  > "$out/record.log" 2>&1 &
bag_pid=$!
trap 'kill -INT "$sim_pid" 2>/dev/null || true; kill -TERM "$bag_pid" 2>/dev/null || true' EXIT
python3 scripts/validate_follow_sim.py | tee "$out/probe.log"
kill -TERM "$bag_pid"
wait "$bag_pid"
python3 scripts/audit_follow_bag.py "$bag"
