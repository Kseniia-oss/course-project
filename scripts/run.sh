#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
case "$1" in T1|T2|T3|T4|DEMO|T5_off|T5_once|T5_stable) ;; *) echo 'Use T1 T2 T3 T4 DEMO T5_off T5_once T5_stable'; exit 2;; esac
python3 -m course26.verify "$MAZE"
if pgrep -x arducopter >/dev/null || ros2 topic list --no-daemon 2>/dev/null | grep -q '^/ap/v1/status$'; then
    echo 'Зупини попередню симуляцію, потім повтори запуск.'; exit 1
fi
if [ ! -e install/course26/share/course26/package.xml ] || [ setup.py -nt install/course26/share/course26/package.xml ]; then
    colcon build --symlink-install --packages-select course26
fi
source install/local_setup.bash
out="$root/runs/$(date +%Y%m%d-%H%M%S)_$1"
mkdir -p "$out/sim"
read -r x y < <(python3 -c "import json; print(*json.load(open('config/r12.json'))['spawn'])")
echo "$out"
(
cd "$out/sim"
exec setsid ros2 launch ardupilot_gz_bringup iris_maze.launch.py rviz:=false lidar_dim:=2 x:="$x" y:="$y" use_gz_sim_gui:="${GUI:-true}"
) > "$out/simulator.log" 2>&1 &
pid=$!
stop_sim() {
    trap - EXIT
    kill -INT -- "-$pid" 2>/dev/null || true
    for i in {1..20}; do if ! kill -0 -- "-$pid" 2>/dev/null; then break; fi; sleep 0.5; done
    kill -TERM -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
}
trap stop_sim EXIT
sleep 5
if ! kill -0 "$pid" 2>/dev/null; then tail -50 "$out/simulator.log"; exit 1; fi
if [ "${LIVE:-0}" = 1 ]; then python3 -m course26.live "$out/data" & fi
status=0
ros2 run course26 mission "$1" "$out/data" --ros-args -p use_sim_time:=true 2>&1 | tee "$out/mission.log" || status=$?
if [ "$status" != 0 ]; then tail -25 "$out/simulator.log"; exit "$status"; fi
if [ "$1" != T1 ]; then python3 -m course26.report runs; fi
sleep 2
