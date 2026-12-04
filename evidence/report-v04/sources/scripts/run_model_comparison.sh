#!/usr/bin/env bash
# Host-side entry: replay the SAME captured frames through each ROS detector.
set -euo pipefail
tools_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
project_dir="${TB4_PROJECT_DIR:-$(dirname "$tools_dir")/treerobot-CV}"
source "$project_dir/scripts/container_common.sh"
tb4_check_image
tb4_check_perception
cd "$TB4_PROJECT_DIR"
mkdir -p "$tools_dir/runs"
run_dir="$(mktemp -d "$tools_dir/runs/model_comparison_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")"
echo "Model comparison output: $run_dir"
docker image inspect "$TB4_IMAGE" > "$run_dir/image.json"
docker run "${tb4_docker_args[@]}" --network none \
  --mount "type=bind,src=$tools_dir,dst=/tools" --env TB4_PROJECT_DIR=/workspace \
  --env ROS_DOMAIN_ID="${TB4_COMPARISON_DOMAIN:-97}" \
  --env OPENBLAS_NUM_THREADS=1 --env OMP_NUM_THREADS=2 \
  "$TB4_IMAGE" bash -lc \
  'source /opt/ros/jazzy/setup.bash
   source /workspace/research_ws/install/setup.bash
   exec python3 /tools/scripts/compare_person_models.py "$@"' \
  comparison --output "/tools/runs/$(basename "$run_dir")" "$@" \
  2>&1 | tee "$run_dir/console.log"
