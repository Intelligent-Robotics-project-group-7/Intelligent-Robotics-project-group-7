#!/usr/bin/env bash
set -eo pipefail
packet=${1:?Choose the fixture basename}
name=${2:?Name this replay}
fixture_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$fixture_root/repo"
source ./group7_env.sh
set -u
if [[ -d "$fixture_root/middleware" ]]; then
    export LD_LIBRARY_PATH="$fixture_root/middleware/lib:$fixture_root/middleware/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH"
    export AMENT_PREFIX_PATH="$fixture_root/middleware:$AMENT_PREFIX_PATH"
fi
export ROS_DOMAIN_ID=${TEST_DOMAIN:-76}
export GROUP7_VISION_IMAGE=group7-vision-mlp-test:jazzy
export GROUP7_VISION_CONTAINER="group7-mlp-coordinate-$name"
container=$GROUP7_VISION_CONTAINER
if docker inspect "$container" >/dev/null 2>&1; then
    printf 'Occupied test container name: %s\n' "$container" >&2
    exit 1
fi
env --default-signal=INT,TERM ros2 launch group7_bringup vision.launch.py vision_mode:=mlp \
    > "$fixture_root/$name.launch.log" 2>&1 &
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
        cat "$fixture_root/$name.launch.log"
        exit 1
    fi
    sleep .25
done
docker exec -e "MLP_COORDINATE_REPORT=/workspace/_mlp_ros_test/$name.coordinates.json" "$container" \
    bash -c 'set -e
source /opt/ros/jazzy/setup.bash
source /workspace/research_ws_docker/install/local_setup.bash
exec python3 /workspace/_mlp_ros_test/replay_coordinates.py "/workspace/_mlp_ros_test/$1.npz" --mode mlp --clock-scale "$2"' \
    coordinate-replay "$packet" "${CLOCK_SCALE:-.4}" > "$fixture_root/$name.replay.log" 2>&1
cleanup
trap - EXIT
cp "$fixture_root/repo/src/robot-CV/_mlp_ros_test/$name.coordinates.json" "$fixture_root/$name.coordinates.json"
