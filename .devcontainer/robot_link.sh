#!/bin/bash
# Connect this container to a real Mini Pupper and show it in RViz in the browser.
#   robot_link IP          the robot's address (on its screen); its stack must be running (start_robot.sh on the robot)
#   robot_link IP --all    also send every topic of this container to the robot (by default only goals, /goal_pose, and
#                          driving commands, /cmd_vel_smoothed, which pass the robot's collision monitor)
#   robot_link --stop      disconnect and close the robot's RViz
# A bridge on each side carries ROS topics over one connection from this container to the robot (TCP port 7447), so
# nothing in Docker or the laptop's firewall needs changing. Topics only: services and actions don't cross.
set -u
D=/tmp/robot_link; mkdir -p "$D"
URL="http://localhost:${RVIZ_NOVNC_PORT:-6082}/vnc.html?autoconnect=true&resize=scale"
stop_group() {   # NAME: stop the process group robot_link started (SIGTERM: a background job ignores SIGINT)
  local g; [ -f "$D/$1.pid" ] || return 0; g=$(cat "$D/$1.pid"); rm -f "$D/$1.pid"
  tr '\0' ' ' < "/proc/$g/cmdline" 2>/dev/null | grep -q "zenoh-bridge-ros2dds\|rviz" || return 0   # not ours any more
  kill -TERM -- "-$g" 2>/dev/null || return 0
  alive() { ps -eo pgid=,stat= | awk -v g="$g" '$1 == g && $2 !~ /^Z/ {f = 1} END {exit !f}'; }   # exited = gone or a zombie
  for _ in $(seq 1 10); do alive || return 0; sleep 0.5; done
  kill -KILL -- "-$g" 2>/dev/null
}
stop() { stop_group rviz; stop_group bridge; }
case "${1:-}" in
  --stop) stop; echo "robot link stopped"; exit 0;;
  ""|-*) sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'; exit 2;;
esac
IP=$1; ALL=${2:-}
[ $# -le 2 ] && { [ -z "$ALL" ] || [ "$ALL" = --all ]; } || { echo "usage: robot_link IP [--all]"; exit 2; }
if [ "$ALL" = --all ]; then PUBS='".*"'; else PUBS='"/goal_pose", "/cmd_vel_smoothed"'; fi
timeout 3 bash -c "</dev/tcp/$IP/7447" 2>/dev/null || {
  echo "FAIL: can't reach a robot at $IP. Check the address on the robot's screen, that this laptop is on the robot's"
  echo "      Wi-Fi, that any VPN is off, and that the robot's start is running (it starts the link)."; exit 1; }
stop
set +u; source /opt/ros/jazzy/setup.bash; set -u
if ros2 topic list --no-daemon 2>/dev/null | grep -qx '/clock\|/scan'; then
  echo "FAIL: a simulation (or another robot stack) is running in this container: its commands would reach the real robot."
  echo "      Stop it first (Ctrl-C in its terminal, or docker restart pupper), then run robot_link again."; exit 1
fi
cat > "$D/bridge.json5" <<EOF
{
  mode: "client",
  connect: { endpoints: ["tcp/$IP:7447"] },
  scouting: { multicast: { enabled: false }, gossip: { enabled: false } },
  plugins: { ros2dds: { allow: {
    publishers: [$PUBS], subscribers: [".*"],
    service_servers: [], service_clients: [], action_servers: [], action_clients: [] } } },
}
EOF
# This container's ROS nodes only look for each other on this machine: the bridge's DDS joins them on the loopback
# interface, with fixed ports so they can find it.
cat > "$D/cyclonedds.xml" <<'EOF'
<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast>
</General><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>30</MaxAutoParticipantIndex>
<Peers><Peer address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>
EOF
env -u ROS_AUTOMATIC_DISCOVERY_RANGE CYCLONEDDS_URI="file://$D/cyclonedds.xml" \
  setsid zenoh-bridge-ros2dds -c "$D/bridge.json5" -r 127.0.0.1:8000 > "$D/bridge.log" 2>&1 &
echo $! > "$D/bridge.pid"
info=""
for _ in $(seq 1 20); do
  info=$(curl -s --max-time 2 "http://127.0.0.1:8000/@/*/router" | python3 -c '
import json, sys
for e in json.load(sys.stdin):
    v = e["value"]; m = v.get("metadata") or {}
    if "ros_domain" in m:
        print(m["ros_domain"], v.get("version", "?").split("-")[0], sum(s.get("whatami") == "client" for s in v.get("sessions", [])))
' 2>/dev/null)
  [ -n "$info" ] && break; sleep 0.5
done
[ -n "$info" ] || { stop; echo "FAIL: no answer from a Mini Pupper's link at $IP, or this container's bridge didn't start (log: $D/bridge.log)"; exit 1; }
read -r DOMAIN RVER LAPTOPS <<< "$info"
LVER=$(zenoh-bridge-ros2dds --version 2>/dev/null | tail -1 | awk '{print $NF}')
[ "$RVER" = "$LVER" ] || echo "WARNING: the robot's link is $RVER, this container's $LVER: update the older one if anything is missing"
WHO="ROS domain $DOMAIN"; [ "$DOMAIN" -ge 21 ] 2>/dev/null && [ "$DOMAIN" -le 40 ] && WHO="group $((DOMAIN - 20))'s robot (ROS domain $DOMAIN)"
set +u; source "$ROS_WORKSPACE/install/setup.bash" 2>/dev/null; set -u
seen=0   # the routes take a moment to settle after the robot's bridge starts: wait for the topic, then for its data
for _ in $(seq 1 20); do ros2 topic list --no-daemon 2>/dev/null | grep -qx /scan && { seen=1; break; }; sleep 1; done
[ "$seen" = 1 ] || { stop; echo "FAIL: connected to $WHO, but its topics aren't arriving (log: $D/bridge.log)"; exit 1; }
timeout 15 ros2 topic echo --once /scan --field header.frame_id >/dev/null 2>&1 || { stop; echo "FAIL: connected to $WHO, but no scan arrives: is its lidar running?"; exit 1; }
timeout 10 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /map --field info.width >/dev/null 2>&1 ||
  echo "(no map yet: SLAM sends one within a few seconds of the start)"
lag=$(timeout 15 python3 - <<'EOF' 2>/dev/null
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node("robot_link_clock"); a = []
n.create_subscription(LaserScan, "/scan", lambda m: a.append(time.time() - m.header.stamp.sec - m.header.stamp.nanosec * 1e-9),
                      qos_profile_sensor_data)
end = time.time() + 8
while len(a) < 10 and time.time() < end: rclpy.spin_once(n, timeout_sec=0.2)
print(round(sorted(a)[len(a) // 2], 1) if a else "")
EOF
)
case "$lag" in ""|-0.*|0.*) ;; *) echo "WARNING: the robot's clock and this laptop's differ by about ${lag#-} s: RViz may show little or nothing.";
  echo "         Set both clocks right (the robot sets its own when its network reaches the internet)";; esac
start_vnc > "$D/desktop.log" 2>&1 || { stop; echo "FAIL: the desktop didn't start ($D/desktop.log)"; exit 1; }
MP4_MODE=robot setsid ros2 launch mini_pupper_4_bringup rviz.launch.py > "$D/rviz.log" 2>&1 < /dev/null &
echo $! > "$D/rviz.pid"
echo "PASS: linked to $WHO at $IP (laptops connected to it: $LAPTOPS)${ALL:+, sending every topic}."
echo "RViz shows it here: $URL"
echo "Send a goal with \"2D Goal Pose\". robot_link --stop disconnects."
