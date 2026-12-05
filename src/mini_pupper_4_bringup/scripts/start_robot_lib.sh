# SPDX-License-Identifier: Apache-2.0
# Helpers for start_robot.sh and calibrate_robot.sh (sourced, not run). start_robot.sh calls begin first.
# On any exit: an e-stop (if anything was armed) and a stop of every process it started, by their PIDs. Every run's
# logs stay in its own folder under MP4_RUNS.
HERE=${HERE:-$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)}
PORT=${PORT:-/dev/ttyAMA0}
LIDAR_PORT=${LIDAR_PORT:-/dev/ttyAMA2}
MP4_WS=${MP4_WS:-~/ros2_ws}
MP4_RUNS=${MP4_RUNS:-~/mp4_runs}
# This robot's own policy export (walker/, getup/, each with the robot's calibration file). Unset: the folder
# calibrate_robot.sh wrote (CALIBRATED), if there is one, else the packaged policies; empty: the packaged policies.
POLICIES_GIVEN=${POLICIES+1}
POLICIES=${POLICIES:-}
CALIBRATED=${CALIBRATED:-$HOME/.config/mini_pupper_4/policies}
CALIBRATED=${CALIBRATED%/}
# Services that drive the servos through the port; none may run during a start. (pi-announce, which shows the Pi's
# address on the robot's screen, sends display frames only and lets go of the port while another program holds it.)
PORT_SERVICES=${PORT_SERVICES:-mp4-robot}
PIDS=()
ARMED_ONCE=0
RESULT=FAIL

say()  { echo "[$(date +%H:%M:%S)] $*"; }
fail() { say "FAIL: $*"; exit 1; }
ok()   { say "ok    $*"; }
pause() { local a; read -r -p "$1 (Enter) " a </dev/tty || true; }

begin() {   # make the run folder, log everything into it, source ROS
  OUT=$MP4_RUNS/start_$(date +%Y%m%d_%H%M%S); mkdir -p "$OUT"
  # tee ignores Ctrl-C: it is in the terminal's foreground group, and if it died the cleanup below would die on its first
  # write (SIGPIPE) before stopping the nodes
  exec > >(trap '' INT; exec tee "$OUT/console.log") 2>&1
  trap finish EXIT
  trap 'say "interrupted"; exit 130' INT TERM HUP      # HUP: the ssh session dropped (run the start inside tmux)
  export MP4_MODE=robot
  # the robot's own settings (written by install_robot.sh with DOMAIN=): the ROS domain, the middleware, the discovery
  case "${ROS_DOMAIN_ID:-}" in ""|0) [ -f ~/.mp4_env ] && { set +u; . ~/.mp4_env; set -u; say "settings from ~/.mp4_env (ROS domain ${ROS_DOMAIN_ID:-?})"; };; esac
  case "${ROS_DOMAIN_ID:-}" in
    ""|0) fail "ROS_DOMAIN_ID is '${ROS_DOMAIN_ID:-unset}': give each robot its own domain (export ROS_DOMAIN_ID=NN, the same on the laptop), so no other robot hears its commands";;
  esac
  set +u; source "$MP4_WS/install/setup.bash"; set -u     # ROS setup files use unset variables
  say "start on $(hostname); logs in $OUT"
  env | grep -E '^(ROS_|RMW_)' | sort > "$OUT/ros_env.txt"
  pick_policies
  say "policies: ${POLICIES:-<the packaged policies>}"
}

pick_policies() {   # POLICIES unset: this robot's calibration from calibrate_robot.sh, when there is one
  local overall
  [ -n "${POLICIES_GIVEN:-}" ] && return 0
  [ -d "$CALIBRATED/walker" ] || return 0
  overall=$(sed -n 's/^ *"overall": "\([A-Z]*\)".*/\1/p' "$CALIBRATED/report.json" 2>/dev/null | head -1)
  # A joint that lost some of its trained range is a warning; a failed check of the walker itself is not walked on.
  local broken
  broken=$(python3 -c 'import json, sys
v = json.load(open(sys.argv[1])).get("verdicts", {})
print("; ".join(k for k, r in v.items() if r == "FAIL" and not k.startswith("getup:") and "trained range" not in k))' \
    "$CALIBRATED/report.json" 2>/dev/null) || broken="no readable report.json"
  [ -z "$broken" ] || fail "this robot's calibration in $CALIBRATED failed a check the walker needs ($broken): run calibrate_robot.sh again (FORCE=1)"
  POLICIES=$CALIBRATED
  say "this robot's calibration (calibrate_robot.sh${overall:+, its checks: $overall}): $POLICIES"
  [ "$overall" = FAIL ] && say "WARN a joint lost some of its trained range: see $CALIBRATED/report.md"
  return 0
}

start_bg() {   # LABEL COMMAND...: run in the background, output to OUT/LABEL.log
  local label=$1; shift
  # A background job of a script starts with SIGINT ignored, and exec keeps that: reset it, so SIGINT stops the job
  # the way Ctrl-C would (ros2 launch then shuts its nodes down; the driver turns the servos off).
  # setsid: its own process group, so stop_pids reaches every node the launch started, not only the launch itself
  setsid python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
    "$@" > "$OUT/$label.log" 2>&1 &
  PIDS+=("$!"); LAST_PID=$!
  say "started $label (pid $!)"
}
link_start() {   # the laptop link: a bridge laptops connect to (robot_link IP in the workshop image); LINK=0: none
  [ "${LINK:-1}" = 1 ] || return 0
  local bridge=${LINK_BRIDGE:-$HOME/.local/bin/zenoh-bridge-ros2dds}
  [ -x "$bridge" ] || { say "no laptop link: $bridge is missing (install_robot.sh installs it)"; return 0; }
  [[ "$ROS_DOMAIN_ID" =~ ^[1-9][0-9]*$ ]] || { say "no laptop link: ROS_DOMAIN_ID '$ROS_DOMAIN_ID' is not a number"; return 0; }
  # Topics only (services and actions need CycloneDDS on both sides; the robot runs Fast DDS). Laptops choose what they
  # take and send; nothing may publish the walker's joint targets but the walker.
  cat > "$OUT/link.json5" <<EOF
{
  mode: "router",
  metadata: { name: "Mini Pupper", ros_domain: ${ROS_DOMAIN_ID} },
  listen: { endpoints: ["tcp/0.0.0.0:7447"] },
  scouting: { multicast: { enabled: false }, gossip: { enabled: false } },
  plugins: { ros2dds: { deny: {
    publishers: [], subscribers: ["/joint_trajectory_controller/joint_trajectory"],
    service_servers: [".*"], service_clients: [".*"], action_servers: [".*"], action_clients: [".*"] } } },
}
EOF
  start_bg link "$bridge" -c "$OUT/link.json5"
  sleep 1; running "$LAST_PID" || { say "no laptop link: its bridge stopped ($OUT/link.log)"; return 0; }
  say "laptops connect with: robot_link $(hostname -I | awk '{print $1}')"
}
running() { local st; st=$(ps -o stat= -p "$1" 2>/dev/null) && [ "${st:0:1}" != Z ]; }   # a zombie has exited
stop_pids() {  # PID...: SIGINT, then SIGTERM, then SIGKILL, waiting on these PIDs only
  local p alive i sig ps=()
  for p in "$@"; do [ -n "$p" ] && ps+=("$p"); done
  [ ${#ps[@]} -eq 0 ] && return 0
  for sig in INT TERM KILL; do
    for p in "${ps[@]}"; do kill -$sig -- "-$p" 2>/dev/null || kill -$sig "$p" 2>/dev/null; done
    for i in $(seq 1 40); do
      alive=0; for p in "${ps[@]}"; do running "$p" && alive=1; done
      [ $alive = 0 ] && return 0
      sleep 0.25
    done
  done
}
stop_all() { stop_pids "${PIDS[@]}"; PIDS=(); }
estop_confirmed() {   # N: the driver has logged more e-stop lines than N
  [ "$(grep -c 'mp4_driver\]: e-stop' "$LOG" 2>/dev/null)" -gt "$1" ]
}
estop() {   # the e-stop file first (no ROS discovery needed), then the /estop topic; true once the driver confirms
  local n0 i
  n0=$(grep -c 'mp4_driver\]: e-stop' "$LOG" 2>/dev/null); n0=${n0:-0}
  if [ -n "${ESTOP_FILE:-}" ]; then
    touch "$ESTOP_FILE"
    for i in $(seq 1 8); do estop_confirmed "$n0" && { say "e-stop confirmed by the driver"; return 0; }; sleep 0.25; done
    say "WARN the driver did not confirm the e-stop file within 2 s: trying the /estop topic"
  fi
  python3 "$HERE/estop.py" --now >> "$OUT/estop.log" 2>&1 || say "WARN /estop: no driver found by discovery"
  for i in $(seq 1 8); do estop_confirmed "$n0" && { say "e-stop confirmed by the driver"; return 0; }; sleep 0.25; done
  grep -q "driver stopped" "$LOG" 2>/dev/null && { say "the driver had already stopped"; return 0; }
  return 1
}

finish() {
  local code=$?
  trap - EXIT TERM
  trap '' PIPE                 # never die half-way through the cleanup
  if [ "$ARMED_ONCE" = 1 ]; then
    # a second Ctrl-C while the e-stop is being confirmed: stop everything at once
    trap 'say "second Ctrl-C: stopping everything NOW (the robot goes limp, then the board stands it up about 2 s later)"; stop_all; echo "INTERRUPTED (second Ctrl-C)" > "$OUT/RESULT.txt"; exit 130' INT
    # "limp" only if the driver says so (its log); else stop everything now: the servos then go limp as the driver exits
    if ! estop; then
      say "the driver did not confirm the e-stop: stopping everything NOW (the robot goes limp, then the board stands it up about 2 s later)"
      stop_all
    fi
    trap '' INT              # from here a Ctrl-C must not skip the cleanup below
    # the driver keeps the robot limp while it runs; when it stops, the board stands the robot up by itself about 2 s later
    say "The robot is limp (for up to 10 min). Hold it or lift it onto the stand, hands clear of the legs, then Enter: it will stand itself up"
    read -r -t 600 _ </dev/tty 2>/dev/null || say "10 min passed: ending the hold (the board stands the robot up)"
  fi
  trap - INT
  stop_all
  [ $code -eq 0 ] && RESULT=PASS
  echo "$RESULT (exit $code)" > "$OUT/RESULT.txt"
  say "$RESULT. Logs: $OUT"
}

servo_port_free() {   # no service of PORT_SERVICES running, and nothing holding the servo port
  local s
  for s in $PORT_SERVICES; do
    systemctl is-active --quiet "$s" 2>/dev/null && fail "the $s service is running and opens $PORT: sudo systemctl stop $s"
  done
  case "$PORT" in
    /dev/pts/*) say "$PORT is a pseudo-terminal (a fake servo board): its port check is skipped"; return 0;;
  esac
  if fuser -s "$PORT" 2>/dev/null; then fuser -v "$PORT"; fail "something holds $PORT (above)"; fi
  ok "nothing holds $PORT"
}

ports_free() {   # nothing else may hold the servo link or the lidar
  servo_port_free
  if fuser -s "$LIDAR_PORT" 2>/dev/null; then fuser -v "$LIDAR_PORT"; fail "something holds $LIDAR_PORT (above)"; fi
  ok "nothing holds $LIDAR_PORT"
}

wait_log() {   # FILE PATTERN SECONDS: true when the pattern appears
  local i
  for i in $(seq 1 $(( $3 * 4 ))); do grep -q -- "$2" "$1" 2>/dev/null && return 0; sleep 0.25; done
  return 1
}

driver_streaming() {   # true while the driver runs and has not stopped streaming
  running "${DRIVER_PID:-0}" && ! grep -q "driver stopped" "$LOG" 2>/dev/null
}
driver_estopped() {   # true if the driver took an e-stop (from any terminal)
  grep -q "e-stop" "$LOG" 2>/dev/null
}
