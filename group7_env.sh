#!/usr/bin/env bash
# ZH: 将本文件与 cyclonedds_group7.xml 放在直接包含 src/ 的仓库根目录。
# EN: Put this file and cyclonedds_group7.xml in the repository root that directly contains src/.
# ZH: 在每个 ROS 终端用 source 加载；只影响该终端和之后启动的子进程。
# EN: Source this in every ROS terminal; it affects that shell and subsequently started child processes.

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  printf '%s\n' 'ZH: 请使用 source ./group7_env.sh。 EN: Use source ./group7_env.sh.' >&2
  exit 1
fi

export GROUP7_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  printf '%s\n' 'ZH: 找不到 ROS 2 Jazzy。 EN: ROS 2 Jazzy setup was not found.' >&2
  return 1
fi
if [[ ! -f "$GROUP7_WS/cyclonedds_group7.xml" ]]; then
  printf '%s\n' 'ZH: 请将 cyclonedds_group7.xml 放在脚本旁边。 EN: Place cyclonedds_group7.xml beside this script.' >&2
  return 1
fi
if [[ ! -f "$GROUP7_WS/install/setup.bash" ]]; then
  printf '%s\n' 'ZH: 请先在仓库根目录构建小组 ROS 包。 EN: Build the team ROS packages at the repository root first.' >&2
  return 1
fi

# ZH: 先加载工作区，再统一通信配置，避免环境钩子覆盖这些设置。
# EN: Source the workspace before setting communication variables so overlay hooks cannot override them.
source /opt/ros/jazzy/setup.bash || return 1
source "$GROUP7_WS/install/setup.bash" || return 1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CYCLONEDDS_URI="file://$GROUP7_WS/cyclonedds_group7.xml"

printf 'GROUP7_WS=%s\nRMW_IMPLEMENTATION=%s\nROS_DOMAIN_ID=%s\nROS_AUTOMATIC_DISCOVERY_RANGE=%s\nCYCLONEDDS_URI=%s\n' \
  "$GROUP7_WS" "$RMW_IMPLEMENTATION" "$ROS_DOMAIN_ID" "$ROS_AUTOMATIC_DISCOVERY_RANGE" "$CYCLONEDDS_URI"
