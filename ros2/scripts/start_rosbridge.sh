#!/usr/bin/env bash
set -eo pipefail

workspace_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ros_setup="/opt/ros/jazzy/setup.bash"
workspace_setup="${workspace_root}/install/setup.bash"

if [[ ! -f "${ros_setup}" ]]; then
  printf 'ROS 2 Jazzy setup not found: %s\n' "${ros_setup}" >&2
  exit 1
fi

if [[ ! -f "${workspace_setup}" ]]; then
  printf 'Pengro ROS workspace setup not found: %s\n' "${workspace_setup}" >&2
  printf 'Build the workspace first: cd "%s" && colcon build --symlink-install\n' \
    "${workspace_root}" >&2
  exit 1
fi

source "${ros_setup}"
source "${workspace_setup}"

ros2_cli="$(command -v ros2)"
/usr/bin/python3 -c \
  'import pengro_interfaces, sys; from pengro_interfaces.srv import ManageExploration, ManageOccupancyMap, MeasureDepth; from rosbridge_library.internal.ros_loader import get_service_class; bridge_type = get_service_class("pengro_interfaces/srv/ManageExploration"); print(f"Python: {sys.executable}"); print(f"Interfaces: {pengro_interfaces.__file__}"); print(f"Loaded {ManageExploration.__module__}, {ManageOccupancyMap.__module__}, and {MeasureDepth.__module__}"); print(f"rosbridge resolves: {bridge_type.__module__}.{bridge_type.__name__}")'

exec /usr/bin/python3 "${ros2_cli}" launch \
  rosbridge_server rosbridge_websocket_launch.xml "$@"
