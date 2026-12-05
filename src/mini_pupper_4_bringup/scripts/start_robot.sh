#!/bin/bash
# SPDX-License-Identifier: Apache-2.0
# Start the whole stack on the robot's Raspberry Pi and walk it on Nav2 goals: one command, one Enter. THE ROBOT WALKS.
#   bash start_robot.sh                          goals typed here or clicked in RViz on a laptop ("2D Goal Pose")
#   GOALS="0.5,0 0.5,0.5" bash start_robot.sh    goals sent in turn, no questions (x,y[,heading deg] each)
# Order: the checks that can refuse (the ROS domain, the ports, the calibration), then every layer with the legs NOT armed
# (the servo board holds the robot's stand), then, when Nav2 is ready, one "hands off, Enter": the driver arms and the
# robot follows the walker. Goals are in the map's frame, which starts at the robot's start pose: x ahead, y to the left,
# metres.
# Stops: Ctrl-C here (the goal is cancelled, the servos go limp), or Enter in the e-stop terminal (estop.py). The start's
# own e-stop is a file the driver watches (no ROS discovery needed), confirmed from the driver's log; the /estop topic
# is the fallback.
# To give up one goal and keep going: bash cancel_goal.sh in another terminal (the robot stops; the next goal is asked).
# At the end the robot is limp until you press Enter; it then stands itself up (the board does that, about 2 s later).
# Settings (environment):
#   POLICIES     this robot's policy export (walker/, getup/ with its calibration); default: the folder calibrate_robot.sh
#                wrote (~/.config/mini_pupper_4/policies) if there is one, else the packaged policies; POLICIES= (empty):
#                the packaged policies
#   SCALE        this robot's odometry scale (default 1.0)        GAIT         rl (default) or classic
#   NAV=X        the Nav2 file config/nav2_<gait>_robot_X.yaml instead of the default: slopes (never turns on the
#                spot, for slopes), fast (the RL walker at 0.12 m/s instead of 0.10)
#   SERVO_MODE   current (default: the servo board's walking preset) or pwm (the gains the policies were identified with)
#   STALL        the odometry's stall watch: log (default: log a walk in place), on (Nav2 then backs up and tries
#                again) or off
#   BURST_VX     forward speed (m/s) the RL walker sends for 3 s when a stall is reported (default 0: off)
#   VX_MAX       the RL walker's and the odometry's forward speed cap (m/s; default 0.12, up to 0.20)
#   CLIMB_VX     forward speed (m/s) the RL walker keeps while tilted on an obstacle (default 0: off)
#   TURN_WZ      the slowest turn on the spot the RL walker sends (rad/s; the launch default 1.0; 0: as Nav2 commands)
#   TURN_CREEP   forward speed added to a turn on the spot (m/s; default 0)
#   BAG=0        no ros2 bag recording        GOAL_TIMEOUT  seconds per goal (default 180)
#   LINK=0       no laptop link (by default laptops can watch and send goals: robot_link <this robot's IP>)
#   ACCEPT_S     seconds to wait for Nav2 to start a goal before sending it once more (default 20)
#   RESEND_M     a goal Nav2 reports reached but SLAM puts more than this far away (m; default 0.15) is sent once more;
#                0: never
#   NO_RT=1      walk without real-time priority (not recommended)
#   PORT, LIDAR_PORT, LIDAR=false, MP4_WS (the workspace, default ~/ros2_ws), MP4_RUNS (the logs, default ~/mp4_runs);
#   a PORT under /dev/pts/ (a fake servo board, for rehearsals) skips the servo port check
set -u
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); . "$HERE/start_robot_lib.sh"
SCALE=${SCALE:-1.0}; GAIT=${GAIT:-rl}
SERVO_MODE=${SERVO_MODE:-current}
begin
GOAL_PID=
trap '[ -n "${GOAL_PID:-}" ] && kill -INT "$GOAL_PID" 2>/dev/null; rm -f "$OUT/goal.pid"; say "interrupted"; exit 130' INT TERM HUP
T0=$(date +%s)
why() { grep -h "driver stopped" "$LOG" | tail -1 | sed "s/.*driver stopped: /   the driver: /"; }   # the cause, from the driver
ports_free
n=$(python3 -B "$HERE/count_publishers.py" /joint_trajectory_controller/joint_trajectory --wait 2 2>/dev/null)
[ "${n:-0}" = 0 ] || fail "a locomotion node is already running (${n} joint-target publisher): stop the other stack first (ros2 node list)"
echo "scale: $SCALE" > "$OUT/scale.txt"

LOG="$OUT/stack.log"; ESTOP_FILE="$(cd "$OUT" && pwd)/ESTOP"   # the driver goes limp when this file exists
MORE=()                                      # launch arguments that may be absent (an empty value is refused)
if [ -n "${NAV:-}" ]; then
  NAVP=$(ros2 pkg prefix mini_pupper_4_bringup)/share/mini_pupper_4_bringup/config/nav2_${GAIT}_robot_$NAV.yaml
  [ -f "$NAVP" ] || fail "no Nav2 file $NAVP"
  MORE+=("nav_params:=$NAVP"); say "Nav2 file: $NAVP"
fi
[ -n "$POLICIES" ] && MORE+=("policies:=$POLICIES")
[ -n "${TURN_CREEP:-}" ] && MORE+=("turn_creep:=$TURN_CREEP")
[ -n "${TURN_WZ:-}" ] && MORE+=("turn_wz:=$TURN_WZ")
[ -n "${CLIMB_VX:-}" ] && MORE+=("climb_vx:=$CLIMB_VX")
[ -n "${BURST_VX:-}" ] && MORE+=("burst_vx:=$BURST_VX")
[ -n "${VX_MAX:-}" ] && MORE+=("vx_max:=$VX_MAX")
MORE+=("stall:=${STALL:-log}" "estop_file:=$ESTOP_FILE")
start_bg stack ros2 launch mini_pupper_4_bringup stack.launch.py gait:="$GAIT" scale:="$SCALE" "${MORE[@]}" \
  port:="$PORT" lidar:="${LIDAR:-true}" servo_mode:="$SERVO_MODE" rviz:=false
DRIVER_PID=$LAST_PID
wait_log "$LOG" "sensors up (not armed)\|not started:\|bring-up failed" 40 || fail "the driver did not report within 40 s (stack.log)"
grep -E "not started:|bring-up failed|WARNING|NO real-time" "$LOG" | sed 's/^/   /'
grep -q "not started:\|bring-up failed" "$LOG" && fail "the driver did not start (above)"
grep -q "differ from the contract's.*arming would be refused" "$LOG" && fail "the driver would refuse to arm: this robot's servo offsets differ from the policies' calibration (above). Make the policies for this robot once: bash $HERE/calibrate_robot.sh (the next start uses them)"
grep -q "arming would be refused" "$LOG" && fail "the driver would refuse to arm (above)"
say "$(grep -o "'temp_now_c': [0-9.]*" "$LOG" | tail -1 | sed "s/'temp_now_c': /hottest servo: /") degC"
if [ "${BAG:-1}" = 1 ]; then   # before arming: a new ROS process stalls the others for about a third of a second on the Pi
  start_bg bag ros2 bag record -o "$OUT/bag" /tf /tf_static /odom /scan /scan_raw /joint_states /cmd_vel /cmd_vel_nav /cmd_vel_smoothed \
    /imu/data /global_costmap/costmap /locomotion/state /plan /goal_pose /map /collision_monitor_state \
    /joint_trajectory_controller/joint_trajectory /stall
  BAG_PID=$LAST_PID
fi
start_bg load bash -c 'while true; do echo "== $(date +%H:%M:%S) $(vcgencmd measure_temp 2>/dev/null)"; top -b -d 2 -n 2 -w 160 | awk "/^top -/{n++} n==2" | head -16; sleep 3; done'
link_start
wait_log "$LOG" "lifecycle_manager_navigation\].*Managed nodes are active" 120 || { grep -E "ERROR|FATAL" "$LOG" | tail -5; fail "Nav2 did not come up in 120 s (stack.log)"; }
n=$(python3 -B "$HERE/count_publishers.py" /joint_trajectory_controller/joint_trajectory --wait 5 2>/dev/null)
[ "${n:-0}" = 1 ] || fail "expected exactly one joint-target publisher (the locomotion layer), found ${n:-0}"
T1=$(date +%s); ok "sensors, SLAM and Nav2 are up, $((T1 - T0)) s after the start; the legs are not armed"
# Real-time priority, from each node's own log line: without it a busy Pi makes the driver miss the board's 100 ms
# watchdog and the robot drops mid-walk.
rt() { grep -q "\[$1-[0-9]*\].*real-time priority [0-9]* (SCHED_FIFO)" "$LOG" && echo yes || echo NO; }
RT_D=$(rt driver); RT_W=$(rt walker); [ "$GAIT" = rl ] || RT_W=yes
say "real-time priority: driver $RT_D, walker $RT_W"
if [ "$RT_D$RT_W" != yesyes ] && [ "${NO_RT:-0}" != 1 ]; then
  fail "no real-time priority (nothing was armed). Run install_robot.sh once, end tmux (tmux kill-server), log in again: 'ulimit -r' must print 60. To walk without it: NO_RT=1"
fi

pause "Hands off the robot, people clear: it stands firm and then walks on goals. Ctrl-C stops it."
ARMED_ONCE=1; T2=$(date +%s)
timeout 10 ros2 service call /mp4_driver/arm std_srvs/srv/Trigger > "$OUT/arm.txt" 2>&1 || { cat "$OUT/arm.txt"; fail "the arm request got no answer"; }
wait_log "$LOG" "driver up:\|not armed:\|arming failed:" 40 || fail "the driver did not report within 40 s of the arm request (stack.log)"
grep -E "not armed:|arming failed:" "$LOG" | sed 's/^/   /'
grep -q "not armed:\|arming failed:" "$LOG" && fail "the driver refused to arm (above)"
grep "driver up:" "$LOG" | grep -q "'streaming': True" || fail "the driver is up but not streaming"
sleep 2; driver_streaming || { why; fail "the driver stopped streaming within 2 s of arming (stack.log)"; }
ok "armed and streaming $(( $(date +%s) - T2 )) s after Enter: ready for goals"
echo "ready: stack up in $((T1 - T0)) s, armed in $(( $(date +%s) - T2 )) s" > "$OUT/timing.txt"

G=0
LIST=(${GOALS:-})
while true; do
  if [ -n "${GOALS:-}" ]; then
    [ $G -ge ${#LIST[@]} ] && break
    IFS=, read -r GX GY GH <<< "${LIST[$G]}"
  else
    read -r -p "Goal x y [heading deg] from the start (x ahead, y left, metres), or click one in RViz; Enter to finish: " GX GY GH </dev/tty || break
    [ -z "${GX:-}" ] && break
  fi
  G=$((G + 1)); GY=${GY:-0}
  # the heading at the goal: given, or the direction from the start to the goal
  read -r QZ QW GHD < <(python3 -c "import math,sys; x,y=float(sys.argv[1]),float(sys.argv[2]); h=sys.argv[3]; a=math.radians(float(h)) if h else (math.atan2(y,x) if (x or y) else 0.0); print(round(math.sin(a/2),4), round(math.cos(a/2),4), round(math.degrees(a),1))" "$GX" "$GY" "${GH:-}")
  driver_streaming || { why; fail "the driver is not streaming: no goal sent (stack.log)"; }
  say "goal $G: ($GX, $GY), heading $GHD deg"
  for ATT in 1 2; do    # ATT 2: the goal sent once more after a short arrival (below)
  # in the background, so that Ctrl-C reaches this script at once; SIGINT makes the sender cancel the goal in Nav2.
  # Nav2 can fail to take a goal ("Failed to send goal response"): if the navigator doesn't log "Begin navigating" within
  # ACCEPT_S seconds (the sender itself takes 6-10 s to start on the Pi), the sender is stopped and the goal sent once more.
  for TRY in 1 2; do
    NB=$(grep -c "bt_navigator\]: Begin navigating" "$LOG")
    timeout -s INT -k 10 "${GOAL_TIMEOUT:-180}" python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
      ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: $GX, y: $GY}, orientation: {z: $QZ, w: $QW}}}}" --feedback \
      > "$OUT/goal_$G.txt" 2>&1 &
    GOAL_PID=$!; echo "$GOAL_PID" > "$OUT/goal.pid"    # cancel_goal.sh: this goal only, the start goes on
    TAKEN=0
    for _ in $(seq $(( ${ACCEPT_S:-20} * 5 ))); do
      [ "$(grep -c "bt_navigator\]: Begin navigating" "$LOG")" -gt "$NB" ] && { TAKEN=1; break; }
      kill -0 "$GOAL_PID" 2>/dev/null || { TAKEN=1; break; }    # the sender ended by itself: its own output tells
      sleep 0.2
    done
    [ $TAKEN = 1 ] || [ $TRY = 2 ] && break
    say "goal $G: Nav2 did not take it within ${ACCEPT_S:-20} s; sending it again"
    echo "goal $G: not taken within ${ACCEPT_S:-20} s, sent again" >> "$OUT/goals.txt"
    kill -INT "$GOAL_PID" 2>/dev/null; wait "$GOAL_PID" 2>/dev/null; mv "$OUT/goal_$G.txt" "$OUT/goal_${G}_lost.txt"
  done
  wait "$GOAL_PID"; GOAL_PID=; rm -f "$OUT/goal.pid"
  RES=$(grep -o "Goal finished with status: [A-Z]*" "$OUT/goal_$G.txt" | tail -1)
  [ -z "$RES" ] && [ -f "$OUT/goal.cancelled" ] && RES="cancelled from outside (cancel_goal.sh)"; rm -f "$OUT/goal.cancelled"
  say "goal $G: ${RES:-no result (timeout ${GOAL_TIMEOUT:-180} s)}"
  # where Nav2 thinks the robot is: read from the goal's last feedback (SLAM's map pose), not asked of a new ROS process;
  # with its distance from the goal ("?" without feedback)
  read -r EX EY DIST < <(python3 - "$OUT/goal_$G.txt" "$GX" "$GY" <<'PY'
import math, re, sys
t = open(sys.argv[1]).read()
m = re.findall(r"current_pose:.*?position:\s*x: ([-0-9.e]+)\s*y: ([-0-9.e]+)", t, re.S)
if m:
    x, y = map(float, m[-1]); print("%.3f %.3f %.3f" % (x, y, math.hypot(x - float(sys.argv[2]), y - float(sys.argv[3]))))
else:
    print("? ? ?")
PY
)
  echo "goal $G ($GX, $GY, heading $GHD): ${RES:-timeout}; map pose at the end ($EX, $EY)" >> "$OUT/goals.txt"
  # A false arrival: Nav2's controller judges arrival on the odometry, which counts a walk in place; SLAM's pose is the
  # better witness. SUCCEEDED but more than RESEND_M from the goal: "SHORT", and the goal is sent once more.
  if [ $ATT = 1 ] && [ "$RES" = "Goal finished with status: SUCCEEDED" ] && [ "$DIST" != "?" ] && \
     python3 -c "import sys; r=float(sys.argv[2]); sys.exit(0 if r > 0 and float(sys.argv[1]) > r else 1)" "$DIST" "${RESEND_M:-0.15}"; then
    driver_estopped && fail "the driver took an e-stop"
    driver_streaming || { why; fail "the driver stopped streaming during goal $G (stack.log): no resend"; }
    say "goal $G: SHORT: SUCCEEDED but SLAM puts the robot $DIST m from the goal; sending it once more"
    echo "goal $G: SHORT ($DIST m from the goal), sent once more" >> "$OUT/goals.txt"
    mv "$OUT/goal_$G.txt" "$OUT/goal_${G}_short.txt"
    continue
  fi
  [ "$RES" = "Goal finished with status: SUCCEEDED" ] && [ "$DIST" = "?" ] && echo "goal $G: SUCCEEDED with no feedback pose: unverified" >> "$OUT/goals.txt"
  break
  done
  driver_estopped && fail "the driver took an e-stop"
  driver_streaming || { why; fail "the driver stopped streaming during goal $G (stack.log): the robot did not walk the rest of it"; }
done
[ -n "${BAG_PID:-}" ] && stop_pids "$BAG_PID"
say "graceful stop: the robot stands, holds about 5 s, then lies down; then hold it"
timeout 30 ros2 service call /mp4_driver/stop std_srvs/srv/Trigger > "$OUT/stop.txt" 2>&1
timeout 20 ros2 run nav2_map_server map_saver_cli -f "$OUT/map" > "$OUT/map_saver.txt" 2>&1 || say "WARN the map was not saved"
grep -h "driver stopped" "$LOG" | tail -1 | sed 's/^/   /'
cat "$OUT/goals.txt" 2>/dev/null
exit 0
