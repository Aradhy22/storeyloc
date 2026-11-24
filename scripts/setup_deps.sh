#!/usr/bin/env bash
# Install system dependencies for the workspace (idempotent). Run from anywhere.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

SUDO=""
[ "$(id -u)" -eq 0 ] || SUDO="sudo"
export DEBIAN_FRONTEND=noninteractive
apt=(apt-get -o Acquire::Retries=3)
install=("${apt[@]}" install -y --no-install-recommends)

# Hand-picked list: StrataSLAM's `install_deps.sh ros` list, plus gtsam/testing/small_gicp vendor packages,
# plus libjpeg-dev and pybind11-dev (rosdep has no keys for these).
pkgs=(
  ca-certificates curl git build-essential
  python3-rosdep python3-vcstool python3-colcon-common-extensions
  cmake make g++ libeigen3-dev libyaml-cpp-dev libopencv-dev libpng-dev libjpeg-dev libgtest-dev libbenchmark-dev
  python3-yaml python3-numpy python3-pytest python3-dev pybind11-dev python3-tk
  ros-jazzy-gtsam ros-jazzy-ros-testing ros-jazzy-small-gicp-vendor
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-default-plugins
  ros-jazzy-launch-ros ros-jazzy-launch-testing ros-jazzy-launch-testing-ros
  ros-jazzy-launch-testing-ament-cmake ros-jazzy-ament-cmake-pytest
)

$SUDO "${apt[@]}" update
$SUDO "${install[@]}" "${pkgs[@]}"

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  $SUDO rosdep init
fi
rosdep update --rosdistro jazzy

if [ -d src ]; then
  # shellcheck disable=SC1091
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
    --skip-keys="libjpeg-dev pybind11"
fi
