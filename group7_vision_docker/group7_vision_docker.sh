#!/usr/bin/env bash
# ZH: 为已有 Gazebo/SLAM/Nav2 提供纯视觉 Docker 构建和启动入口。
# EN: Build and run perception in Docker alongside existing Gazebo/SLAM/Nav2.
set -euo pipefail

TOOLS_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
GROUP7_ROOT="$(cd -- "$TOOLS_DIR/.." && pwd)"
CV_DIR="${GROUP7_CV_DIR:-$GROUP7_ROOT/src/robot-CV}"
VISION_IMAGE="${GROUP7_VISION_IMAGE:-group7-vision-lite:jazzy}"
CONTAINER="${GROUP7_VISION_CONTAINER:-group7-vision}"
SDK_NAME=onnxruntime-linux-x64-1.20.0
SDK_ARCHIVE="$TOOLS_DIR/$SDK_NAME-group7.tgz"
SDK_SHA256=36383b7bda5c68dee3a5ccef8ed37a5ae8e7015b2b1fe2c49046354bd43a1a2a
SDK_PARENT="$CV_DIR/downloads/group7_onnxruntime"
DDS_XML="${GROUP7_CYCLONE_XML:-$GROUP7_ROOT/cyclonedds_group7.xml}"
MODE="${1:-help}"
if [ "$#" -gt 0 ]; then shift; fi

fail() { printf '%s\n' "$1" >&2; exit 1; }
if [[ "$MODE" == help || "$MODE" == --help ]]; then
    printf '%s\n' \
      'ZH: build=准备镜像和编译；run=启动纯视觉；shell=进入运行容器；stop=停止视觉。' \
      'EN: build=prepare/compile; run=start perception; shell=enter container; stop=stop perception.'
    exit 0
fi
[[ "$(uname -s)" == Linux && "$(uname -m)" == x86_64 ]] || \
    fail 'ZH: 请在 Ubuntu x86_64 虚拟机执行。 EN: Run in the x86_64 Ubuntu VM.'
command -v docker >/dev/null || fail 'ZH: 先运行队友的 Docker bootstrap。 EN: Run the teammate Docker bootstrap first.'
docker info >/dev/null || fail 'ZH: 请启动 Docker，并以有 Docker 权限的普通用户运行。 EN: Start Docker and use a Docker-enabled normal user.'

TTY_ARGS=()
if [[ -t 0 && -t 1 ]]; then TTY_ARGS=(-it); fi

if [[ "$MODE" == stop ]]; then
    exec docker stop "$CONTAINER"
fi
if [[ "$MODE" == shell ]]; then
    exec docker exec "${TTY_ARGS[@]}" "$CONTAINER" bash -c \
      'set -e; source /opt/ros/jazzy/setup.bash; source /workspace/research_ws_docker/install/local_setup.bash; exec bash --noprofile --norc'
fi

[[ -f "$CV_DIR/config/person_models.json" && -f "$CV_DIR/scripts/person_models.py" ]] || \
    fail "ZH: 找不到 robot-CV，请把工具目录放在仓库根目录。 EN: Put the tools directory at the repository root: $CV_DIR"
[[ "$CV_DIR" != *,* && "$TOOLS_DIR" != *,* && "$DDS_XML" != *,* ]] || \
    fail 'ZH: Docker 挂载路径不能含逗号。 EN: Docker mount paths cannot contain commas.'

# ZH: 容器用普通用户写入挂载目录；原生构建产物不参与容器编译。
# EN: Use the caller UID/GID for mounted files; native build artifacts are not used.
COMMON=(--rm --init --user "$(id -u):$(id -g)"
    --env HOME=/tmp --env ROS_HOME=/tmp/.ros
    --cap-drop ALL --security-opt no-new-privileges --pids-limit 1024
    --mount "type=bind,src=$CV_DIR,dst=/workspace")

if [[ "$MODE" == build ]]; then
    [[ -f "$SDK_ARCHIVE" ]] || fail "ZH: 工具包缺少 SDK。 EN: Missing bundled SDK: $SDK_ARCHIVE"
    printf '%s  %s\n' "$SDK_SHA256" "$SDK_ARCHIVE" | sha256sum --check -
    mkdir -p "$SDK_PARENT" "$CV_DIR/research_ws_docker"
    tar -xzf "$SDK_ARCHIVE" -C "$SDK_PARENT"
    # ZH: 让宿主机工作区扫描跳过 Docker 构建目录，避免重复发现包。
    # EN: Exclude Docker build outputs from host workspace package discovery.
    touch "$CV_DIR/research_ws_docker/COLCON_IGNORE"
    printf '%s\n' '*' > "$CV_DIR/research_ws_docker/.gitignore"

    # ZH: 从 ROS 基础镜像直接构建纯视觉环境，减少仿真依赖的磁盘占用。
    # EN: Build perception directly on ROS base to avoid simulator dependencies on disk.
    docker build -f "$TOOLS_DIR/Dockerfile.group7_vision" \
      -t "$VISION_IMAGE" "$TOOLS_DIR"

    docker run "${COMMON[@]}" --network bridge \
      --mount "type=bind,src=$TOOLS_DIR,dst=/group7_vision_tools,readonly" \
      "$VISION_IMAGE" python3 /group7_vision_tools/prepare_live_assets.py /workspace

    # ZH: 使用 Docker 专用输出目录和已验证的本地 SDK，跳过失效的 GitHub 附件。
    # EN: Use Docker-only outputs and the verified local SDK, bypassing the failed GitHub asset.
    docker run "${COMMON[@]}" --network bridge \
      --env CMAKE_BUILD_PARALLEL_LEVEL=1 "$VISION_IMAGE" bash -c '
        set -e
        source /opt/ros/jazzy/setup.bash
        cd /workspace/research_ws_docker
        colcon --log-base log build \
          --base-paths /workspace/research_ws/src \
          --build-base build --install-base install \
          --executor sequential --cmake-force-configure \
          --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
          -DONNX_GPU=OFF -DONNXRUNTIME_VERSION=1.20.0 \
          -DONNXRUNTIME_ROOT=/workspace/downloads/group7_onnxruntime/onnxruntime-linux-x64-1.20.0
        source install/local_setup.bash
        ros2 pkg prefix yolo_ros
        ros2 pkg prefix yolo_msgs
        python3 -c "import cv_bridge, message_filters, scipy, vision_msgs, tf2_geometry_msgs; print(\"Python imports OK\")"
        python3 /workspace/scripts/person_models.py path yolo26n
      '
    printf '%s\n' 'ZH: Docker 视觉构建成功。 EN: Docker perception build succeeded.'
    exit 0
fi

if [[ "$MODE" == run ]]; then
    [[ -f "$DDS_XML" ]] || fail "ZH: 缺少当前公共 DDS 配置，可用 GROUP7_CYCLONE_XML 指定。 EN: Set GROUP7_CYCLONE_XML to the existing shared DDS config: $DDS_XML"
    [[ -f "$CV_DIR/research_ws_docker/install/local_setup.bash" ]] || \
      fail 'ZH: 先执行 build 并确认成功。 EN: Run build successfully first.'
    [[ -f "$TOOLS_DIR/perception_only.launch.py" ]] || fail 'ZH: 缺少视觉 launch。 EN: Missing perception launch.'
    docker image inspect "$VISION_IMAGE" >/dev/null
    # ZH: host 网络用于同一 Ubuntu 的 ROS 发现；域号须与已有仿真一致。
    # EN: Host networking enables local ROS discovery; match the simulator domain ID.
    exec docker run "${COMMON[@]}" "${TTY_ARGS[@]}" --name "$CONTAINER" \
      --network host --ipc host \
      --cpus "${GROUP7_VISION_CPUS:-2}" --memory "${GROUP7_VISION_MEMORY:-2g}" \
      --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}" \
      --env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      --env ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      --env CYCLONEDDS_URI=file:///group7_cyclonedds.xml \
      --mount "type=bind,src=$DDS_XML,dst=/group7_cyclonedds.xml,readonly" \
      --mount "type=bind,src=$TOOLS_DIR,dst=/group7_vision_tools,readonly" \
      "$VISION_IMAGE" bash -c '
        set -e
        source /opt/ros/jazzy/setup.bash
        source /workspace/research_ws_docker/install/local_setup.bash
        exec ros2 launch /group7_vision_tools/perception_only.launch.py cv_dir:=/workspace "$@"
      ' group7-vision "$@"
fi

fail 'ZH: 参数应为 build/run/shell/stop/help。 EN: Use build/run/shell/stop/help.'
