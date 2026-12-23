#!/usr/bin/env bash
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
source /opt/ros/"${ROS_DISTRO:-humble}"/setup.bash
target=robot_application_toolkit
paths=(ros2 third_party/3dconnexion_ros2)
modules=(third_party/3dconnexion_ros2)
case "${1:-}" in
  --calibration)
    target=robot_calibration_ros
    paths+=(third_party/industry_cv/ros2)
    modules+=(third_party/industry_cv third_party/camera_calibration_toolkit)
    ;;
  "") ;;
  *) echo "usage: bash scripts/build.sh [--calibration]" >&2; exit 2 ;;
esac
git submodule update --init --recursive -- "${modules[@]}"
colcon build --symlink-install --base-paths "${paths[@]}" --packages-up-to "$target"
