# SPDX-License-Identifier: Apache-2.0
"""Turn the armed robot on the spot by /cmd_vel (no Nav2 goal under way) and measure each segment with the raw gyro.
Run while start_robot.sh waits at its goal prompt (the robot armed), in another terminal on the Pi:
    python3 turn_test.py OUT.json ['vx,wz,seconds;...' | after_walk]   (default: stand, right 0.6, left 0.6, right 0.5, right 0.6 + 0.03 m/s)
Each segment is published at 20 Hz; between segments the robot stands. Ctrl-C sends a stop. Prints one line per segment:
the command, the turn the gyro measured (deg) and its mean rate (deg/s)."""
import json, math, sys, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu

DEFAULT = "0,0,3;0,-0.6,8;0,0,3;0,0.6,8;0,0,3;0,-0.5,8;0,0,3;0.03,-0.6,8;0,0,2"
# "after_walk": 2 s forward at 0.1 m/s, then a turn on the spot as three 2 s segments (when did it start?), 1 s standing;
# rates right 0.6 (Nav2's turn rate), then 1.0 and 1.2 both ways. Run it with the start's TURN_WZ=0 so the rates are as sent.
AFTER_WALK = [-0.6, -1.0, 1.0, -1.0, -1.2, 1.0, -1.0, -1.2]
PRESETS = {"after_walk": ";".join(f"0.1,0,2;0,{w},2;0,{w},2;0,{w},2;0,0,1" for w in AFTER_WALK)}


def verdicts(res):
    """Per walk-then-turn block: TURNED if the first 2 s of the turn went the commanded way by at least 15 deg."""
    out = []
    for i, r in enumerate(res):
        if r["vx"] == 0 and r["wz"] != 0 and (i == 0 or res[i - 1]["wz"] != r["wz"]):
            seg = [x for x in res[i:i + 3] if x["wz"] == r["wz"] and x["vx"] == 0]
            first = r["gyro_deg"] * (1 if r["wz"] > 0 else -1)
            total = sum(x["gyro_deg"] for x in seg)
            out.append({"wz": r["wz"], "first_2s_deg": r["gyro_deg"], "total_deg": round(total, 1),
                        "turned": first >= 15.0})
    return out


class TurnTest(Node):
    def __init__(self):
        super().__init__("turn_test")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.t_last = None
        self.yaw = 0.0
        self.n = 0
        self.create_subscription(Imu, "/imu/data", self.on_imu, 50)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t_last is not None and 0 < t - self.t_last < 0.2:
            self.yaw += m.angular_velocity.z * (t - self.t_last)
        self.t_last = t
        self.n += 1

    def send(self, vx, wz):
        m = Twist()
        m.linear.x, m.angular.z = float(vx), float(wz)
        self.pub.publish(m)


def main():
    out = sys.argv[1]
    arg = sys.argv[2] if len(sys.argv) > 2 else DEFAULT
    seq = [tuple(map(float, s.split(","))) for s in PRESETS.get(arg, arg).split(";")]
    rclpy.init()
    n = TurnTest()
    t_end = time.monotonic() + 5
    while n.n < 20 and time.monotonic() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    if n.n < 20:
        print("no /imu/data: is the stack up?")
        return 1
    res = []
    try:
        for vx, wz, s in seq:
            y0, t0 = n.yaw, time.monotonic()
            while time.monotonic() - t0 < s:
                n.send(vx, wz)
                end = time.monotonic() + 0.05
                while time.monotonic() < end:
                    rclpy.spin_once(n, timeout_sec=max(0.0, end - time.monotonic()))
            d = math.degrees(n.yaw - y0)
            res.append({"vx": vx, "wz": wz, "s": s, "gyro_deg": round(d, 1), "rate_deg_s": round(d / s, 1),
                        "commanded_deg": round(math.degrees(wz * s), 1)})
            print(f"vx {vx:+.2f} wz {wz:+.2f} for {s:.0f} s: gyro {d:+7.1f} deg ({d / s:+6.1f} deg/s; commanded {math.degrees(wz * s):+.0f})",
                  flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(10):
            n.send(0, 0)
            time.sleep(0.05)
        v = verdicts(res)
        for b in v:
            print(f"turn {b['wz']:+.1f} rad/s: first 2 s {b['first_2s_deg']:+6.1f} deg, total {b['total_deg']:+7.1f} deg: "
                  f"{'TURNED' if b['turned'] else 'STOOD'}", flush=True)
        json.dump({"segments": res, "blocks": v}, open(out, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
