#!/usr/bin/env bash
# Install dependencies for this workspace without building or launching it.
set -eo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."

# https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
source /etc/os-release
if [[ $ID != ubuntu || $VERSION_ID != 24.04 ]]; then
    echo "This installer requires Ubuntu 24.04 for ROS 2 Jazzy." >&2
    exit 1
fi
if (( EUID == 0 )); then
    echo "Run this script as your regular user. It calls sudo when needed." >&2
    exit 1
fi

sudo apt-get update
sudo apt-get install -y ca-certificates curl git software-properties-common
if [[ $(locale charmap) != UTF-8 ]]; then
    sudo apt-get install -y locales
    sudo locale-gen en_US.UTF-8
    sudo update-locale LANG=en_US.UTF-8
    export LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8
fi

# A '-' marks a missing checkout. Leave existing submodule branches alone.
git submodule status | while read -r revision path; do
    if [[ $revision == -* ]]; then
        git submodule update --init --recursive -- "$path"
    fi
done

sudo add-apt-repository -y universe
if ! dpkg-query -W -f='${Status}' ros2-apt-source 2>/dev/null | grep -q 'install ok installed'; then
    releases=https://github.com/ros-infrastructure/ros-apt-source/releases
    latest=$(curl -fsSL -o /dev/null -w '%{url_effective}' "$releases/latest")
    version=${latest##*/}
    deb=$(mktemp --suffix=.deb)
    trap 'rm -f "$deb"' EXIT
    curl -fsSL -o "$deb" "$releases/download/$version/ros2-apt-source_${version}.noble_all.deb"
    sudo dpkg -i "$deb"
fi

sudo apt-get update
sudo apt-get install -y ros-jazzy-ros-base ros-dev-tools python3-rosdep
source /opt/ros/jazzy/setup.bash

# Native dependencies and camera plugins also installed by .devcontainer/Dockerfile.
sudo apt-get install -y \
    ros-jazzy-ffmpeg-image-transport-msgs libpcl-dev libopencv-dev \
    libglfw3-dev libx11-dev xorg-dev libxkbcommon-dev \
    gstreamer1.0-tools gstreamer1.0-nice gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly gstreamer1.0-plugins-good \
    libgstreamer1.0-dev libglib2.0-dev gir1.2-gst-plugins-bad-1.0

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi
rosdep update

# Exclude the SDK's ROS 1 driver, just as colcon_defaults.yaml does for builds.
paths=$(colcon list --base-paths src --packages-ignore unitree_lidar_ros --paths-only)
mapfile -t packages <<< "$paths"
# ros-dev-tools provides the ament_python build type. The SDK's pcl key
# corresponds to libpcl-dev, installed above.
rosdep install --from-paths "${packages[@]}" --ignore-src --rosdistro jazzy \
    --skip-keys "ament_python pcl" -y -r
