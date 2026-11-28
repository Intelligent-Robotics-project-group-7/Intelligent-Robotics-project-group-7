#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
tar -xf branch.tar
source scripts/container_common.sh
tb4_check_image
bash scripts/run_env.sh bash -c 'python3 -m pytest -q -p no:cacheprovider tests && python3 phase5_handoff_probe.py' 2>&1 | tee mock_probe.log

assets="$1"
mkdir -p downloads/phase2 research_ws
docker run "${tb4_docker_args[@]}" --network none --env TB4_MODEL=yolo26s     --mount "type=bind,src=$assets/downloads/phase2,dst=/workspace/downloads/phase2,readonly"     --mount "type=bind,src=$assets/research_ws,dst=/workspace/research_ws,readonly"     "$TB4_IMAGE" bash -c '
        set -e
        python3 phase5_handoff_probe.py --live > gazebo_handoff.log 2>&1 &
        probe=$!
        trap "kill $probe 2>/dev/null || true" EXIT
        bash scripts/run_tracking_case.sh torso_occlusion
        if ! wait "$probe"; then
            cat gazebo_handoff.log
            exit 1
        fi
        cat gazebo_handoff.log
    ' 2>&1 | tee gazebo_case.log
