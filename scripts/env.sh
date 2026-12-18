#!/usr/bin/env bash
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root" || exit 1
export ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
if [ ! -f /opt/ros/jazzy/setup.bash ] || [ ! -f "$ARDU_WS/install/setup.bash" ]; then
    echo "Не бачу /opt/ros/jazzy/setup.bash або $ARDU_WS/install/setup.bash"
    echo "Якщо робочий простір в іншій папці, задай ARDU_WS перед запуском."
    return 1
fi
source /opt/ros/jazzy/setup.bash
source "$ARDU_WS/install/setup.bash"
export PATH="$PATH:$HOME/venv-ardupilot/bin:$HOME/.local/bin"
export GZ_VERSION=harmonic R12_SIM=maze GZ_PARTITION="r12_$(id -u)" ROS_DOMAIN_ID=0
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
for pkg in ardupilot_gazebo ardupilot_gz_description ardupilot_gz_gazebo; do
    prefix="$(ros2 pkg prefix "$pkg")" || return 1
    export GZ_SIM_RESOURCE_PATH="$prefix/share:$prefix/share/$pkg/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
    export SDF_PATH="$prefix/share${SDF_PATH:+:$SDF_PATH}"
done
export MAZE="$(ros2 pkg prefix --share ardupilot_gz_gazebo)/worlds/maze.sdf"
export BRINGUP="$(ros2 pkg prefix --share ardupilot_gz_bringup)"
