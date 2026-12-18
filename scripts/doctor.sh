#!/usr/bin/env bash
set -o pipefail
cd "$(dirname "$0")/.." || exit 1
{
echo "R12 • Ubuntu / Jazzy • перевірка без польоту"
uname -sm
cat /etc/os-release | grep PRETTY_NAME
python3 --version
for file in /opt/ros/jazzy/setup.bash "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"; do
    if test -f "$file"; then echo "OK $file"; else echo "MISSING $file"; fi
done
if ! source scripts/env.sh; then echo 'Перевір шляхи до ROS і ardu_ws'; exit 1; fi
bad=0
for cmd in ros2 gz colcon mavproxy.py; do command -v "$cmd" || { echo "MISSING $cmd"; bad=1; }; done
for pkg in ardupilot_gz_bringup ardupilot_msgs ardupilot_sitl ros_gz_bridge micro_ros_agent; do
    ros2 pkg prefix "$pkg" || bad=1
done
for file in "$MAZE" "$BRINGUP/launch/iris_maze.launch.py" "$BRINGUP/config/iris_2Dlidar_bridge.yaml"; do
    test -f "$file" && echo "OK $file" || { echo "MISSING $file"; bad=1; }
done
gz sim --versions
python3 -c "import course26.ros_io,course26.flight,matplotlib; print('OK Python / ROS 2')" || bad=1
python3 -m course26.verify "$MAZE" || bad=1
if [ "$bad" = 0 ]; then echo "DOCTOR OK"; else echo "DOCTOR FAILED"; fi
exit "$bad"
} 2>&1 | tee doctor.txt
