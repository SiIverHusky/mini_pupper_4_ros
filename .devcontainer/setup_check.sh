#!/bin/bash
# The check before the workshop: starts the simulated robot and RViz, shows them in the browser, checks the simulator's
# topics and reports how fast this computer runs the simulation. Ctrl-C ends it.
set -uo pipefail
set +u; source /opt/ros/jazzy/setup.bash; source "${HOME}/ros2_ws/install/setup.bash"; set -u
export MP4_MODE=sim ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
LOG=/tmp/setup_check; mkdir -p "$LOG"
pids=()
# each launch runs in its own process group (setsid), so one signal stops all of its nodes
finish() {
    trap - INT TERM EXIT
    for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
    for _ in {1..50}; do
        alive=0; for p in "${pids[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
        [ $alive -eq 0 ] && break; sleep 0.2
    done
    for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
    echo "Stopped."
    exit "${1:-0}"
}
trap 'finish 0' INT TERM
trap 'finish $?' EXIT

echo "Starting the desktop..."
if ! start_vnc > "$LOG/desktop.log" 2>&1; then
    echo "FAIL: the desktop didn't start. Details: $LOG/desktop.log"
    echo "      hint: remove the container (docker rm -f <name>) and make it again with docker run"; exit 1
fi
echo "Starting the simulator and RViz (this takes under a minute)..."
setsid ros2 launch mini_pupper_4_bringup sim.launch.py > "$LOG/sim.log" 2>&1 < /dev/null & pids+=($!)
setsid ros2 launch mini_pupper_4_bringup rviz.launch.py > "$LOG/rviz.log" 2>&1 < /dev/null & pids+=($!)
sleep 20
ros2 run mini_pupper_4_bringup check sim; ok=$?
sleep 10
rtf=$(grep -o "real-time factor [0-9.]*" "$LOG/sim.log" | tail -1 | awk '{print $3}')
echo
if [ -z "$rtf" ]; then
    echo "FAIL: the simulator didn't report its speed. Details: $LOG/sim.log"; ok=1
else
    echo "Simulation speed: ${rtf} x real time (1.0 is full speed)."
fi
echo
echo "Now open this address in your web browser: http://localhost:6082/vnc.html?autoconnect=true&resize=scale"
echo "You should see RViz: a grid on a dark background, with the Displays panel on the left."
echo
[ $ok -eq 0 ] && echo "setup check: PASS" || echo "setup check: FAIL"
echo "Press Ctrl-C when you've seen RViz in the browser."
while true; do sleep 1; done
