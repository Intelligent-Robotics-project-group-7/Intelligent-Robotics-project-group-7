#!/usr/bin/env bash
set -eo pipefail
fixture_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$fixture_root/repo"
source ./group7_env.sh
set -u
if [[ -d "$fixture_root/middleware" ]]; then
    export LD_LIBRARY_PATH="$fixture_root/middleware/lib:$fixture_root/middleware/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
    export AMENT_PREFIX_PATH="$fixture_root/middleware:$AMENT_PREFIX_PATH"
fi
export ROS_DOMAIN_ID=${TEST_DOMAIN:-77}
export GROUP7_VISION_IMAGE=group7-vision-mlp-test:jazzy
export GROUP7_VISION_CPUS=2 GROUP7_VISION_MEMORY=2g
test_input=${TEST_INPUT:-fps-actor-stock/frames.jsonl}
out="$fixture_root/fps-sweep"
mkdir -p "$out"

run_case() (
    mode=$1
    limit=$2
    label="${RUN_VARIANT:-}$mode-$limit"
    export GROUP7_VISION_CONTAINER="group7-fps-$label"
    container=$GROUP7_VISION_CONTAINER
    if docker inspect "$container" >/dev/null 2>&1; then
        printf 'Occupied test container name: %s\n' "$container" >&2
        exit 1
    fi
    env --default-signal=INT,TERM ros2 launch group7_bringup vision.launch.py \
        "vision_mode:=$mode" "max_fps:=$limit" threads:=2 > "$out/$label.launch.log" 2>&1 &
    leader=$!
    cleanup() {
        if kill -0 "$leader" 2>/dev/null; then
            kill -INT "$leader"
            wait "$leader" || true
        fi
        if docker inspect "$container" >/dev/null 2>&1; then
            printf 'Launch left the test container running: %s\n' "$container" >&2
            return 1
        fi
    }
    trap cleanup EXIT
    for _ in $(seq 1 60); do
        if docker inspect "$container" >/dev/null 2>&1; then break; fi
        if ! kill -0 "$leader" 2>/dev/null; then
            cat "$out/$label.launch.log"
            exit 1
        fi
        sleep .25
    done
    docker inspect --format '{{.HostConfig.NanoCpus}} {{.HostConfig.Memory}} {{.Image}}' "$container" > "$out/$label.container.txt"
    docker exec -e OPENBLAS_NUM_THREADS=1 "$container" bash -c 'set -e
source /opt/ros/jazzy/setup.bash
source /workspace/research_ws_docker/install/local_setup.bash
exec python3 /workspace/_mlp_ros_test/measure_vision_fps.py "/workspace/_mlp_ros_test/$1" \
    "/workspace/_mlp_ros_test/fps-$2.json" --mode "$3" --max-fps "$4" --input-fps 12 --duration "$5"' \
        fps-probe "$test_input" "$label" "$mode" "$limit" "${TEST_DURATION:-12}" > "$out/$label.replay.log" 2>&1
    cleanup
    trap - EXIT
    cp "$fixture_root/repo/src/robot-CV/_mlp_ros_test/fps-$label.json" "$out/$label.json"
    printf 'Completed mode %s with cap %s fps\n' "$mode" "$limit"
    cat "$out/$label.replay.log"
)

if [[ $# -eq 2 ]]; then
    run_case "$@"
else
    run_case depth 1
    run_case mlp 1
    run_case mlp 3
    run_case depth 3
    run_case depth 5
    run_case mlp 5
fi
