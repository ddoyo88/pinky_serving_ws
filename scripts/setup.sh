#!/usr/bin/env bash
# bash scripts/setup.sh — 처음 한 번: 의존성 설치 + 서브모듈 + 빌드 (Ubuntu 24.04 + ROS 2 Jazzy 설치된 PC).
# sudo 비밀번호는 apt 단계에서 직접 입력합니다. 다시 실행해도 됩니다 (이미 있는 것은 건너뜀).
set -e
ws="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"; cd "$ws"
[ -f /opt/ros/jazzy/setup.bash ] || { echo "ROS 2 Jazzy가 없습니다: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html"; exit 1; }
git submodule update --init --recursive
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions \
     ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-slam-toolbox \
     python3-opencv python3-matplotlib python3-numpy python3-yaml python3-scipy python3-pil fonts-noto-cjk v4l-utils
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update
set +u; source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
pip install --break-system-packages "mujoco==3.6.0" "trimesh>=4,<5" "pycollada>=0.9,<1"
colcon build --symlink-install --packages-up-to pinky_mujoco pinky_navigation pinky_serving_sim pinky_dashboard pinky_cafe_description
echo; echo "준비 끝. 실행: bash scripts/run.sh   → 브라우저 http://localhost:8080"
