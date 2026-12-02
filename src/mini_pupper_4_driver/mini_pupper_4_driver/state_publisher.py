# SPDX-License-Identifier: Apache-2.0
"""/joint_states and /imu/data, published from a child process.

Why a child process: rclpy's publish() keeps Python's global interpreter lock while it is inside the middleware, and the
middleware can block for hundreds of milliseconds (seen while other nodes start next to the driver). Every thread of the
process stops for that time, the driver's control thread included, and the servo board disarms after 100 ms without a
target frame. In a child process such a block delays only the messages.

The driver node packs each frame (``pack``) and writes it to the child's stdin without ever waiting (``ChildSink``: a
frame that does not fit in the pipe is dropped and counted). The child (``python3 -m mini_pupper_4_driver.state_publisher
--ros-args ...``) publishes every frame in order and exits when the pipe closes, so it never outlives the driver.
``InProcessSink`` publishes from the calling thread, as before (for tests without ROS).
"""
import fcntl
import os
import re
import signal
import struct
import subprocess
import sys
import time

# tick, JointState stamp (ns), IMU flag, IMU stamp (ns), 12 positions, 12 velocities, orientation w x y z, gyro, accel
FRAME = struct.Struct("<IqBq12d12d4d3d3d")


def stamp_ns(t_mono: float) -> int:
    """Wall-clock nanoseconds of a ``time.monotonic()`` instant (the node's clock: no /clock, no use_sim_time)."""
    return time.time_ns() - int(round((time.monotonic() - t_mono) * 1e9))


def pack(st, with_imu: bool) -> bytes:
    """One driver state (``core.DriverState``) as a frame; the IMU part is published only when ``with_imu``."""
    return FRAME.pack(int(st.tick) & 0xFFFFFFFF, stamp_ns(st.stamp), 1 if with_imu else 0,
                      stamp_ns(st.imu_stamp) if with_imu else 0,
                      *(float(v) for v in st.position), *(float(v) for v in st.velocity),
                      *(float(v) for v in st.orientation), *(float(v) for v in st.gyro), *(float(v) for v in st.accel))


def publish_frame(frame: bytes, names, pub_js, pub_imu, JointState, Imu, Time) -> None:
    v = FRAME.unpack(frame)
    js = JointState()
    js.header.stamp = Time(nanoseconds=v[1]).to_msg()
    js.name = list(names)
    js.position = list(v[4:16])
    js.velocity = list(v[16:28])
    pub_js.publish(js)
    if v[2]:
        m = Imu()
        m.header.stamp, m.header.frame_id = Time(nanoseconds=v[3]).to_msg(), "imu_link"
        m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z = v[28:32]
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = v[32:35]
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = v[35:38]
        pub_imu.publish(m)


class InProcessSink:
    """Publishes from the calling thread, on ``node``'s own publishers."""

    def __init__(self, node, names, JointState, Imu, Time):
        self._args = (names, node.create_publisher(JointState, "joint_states", 10),
                      node.create_publisher(Imu, "imu/data", 10), JointState, Imu, Time)
        self.dropped = 0

    def send(self, frame: bytes) -> None:
        publish_frame(frame, *self._args)

    def close(self) -> None:
        pass


def child_ros_args(argv) -> list:
    """The driver's ROS arguments for the child, without node-name remaps (the child has its own name); namespace and
    topic remaps are kept, so the child publishes on the same topics."""
    if "--ros-args" not in argv:
        return []
    out, it = [], iter(argv[argv.index("--ros-args"):])
    node_rule = re.compile(r"^([^:]*:)?__(node|name):=")
    for a in it:
        if a in ("-r", "--remap"):
            rule = next(it, "")
            if not node_rule.match(rule):
                out += [a, rule]
        elif not node_rule.match(a):
            out.append(a)
    return out


class ChildSink:
    """Starts the child publisher; ``send`` never blocks."""

    def __init__(self, names, argv=None, out=print):
        cmd = [sys.executable, "-m", "mini_pupper_4_driver.state_publisher", ",".join(names),
               *child_ros_args(sys.argv if argv is None else argv)]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, close_fds=True)
        self.fd = self.proc.stdin.fileno()
        fcntl.fcntl(self.fd, fcntl.F_SETFL, fcntl.fcntl(self.fd, fcntl.F_GETFL) | os.O_NONBLOCK)
        self.out = out
        self.dropped = 0
        self._dead = False

    def send(self, frame: bytes) -> None:
        if self._dead:
            return
        try:
            os.write(self.fd, frame)          # at most PIPE_BUF bytes: written whole or not at all
        except BlockingIOError:
            self.dropped += 1
            if self.dropped == 1:
                self.out("WARNING: the state publisher is behind: frames dropped (counted)")
        except (BrokenPipeError, OSError):
            self._dead = True
            self.out(f"WARNING: the state publisher process ended (exit {self.proc.poll()}): no more /joint_states "
                     "or /imu/data")

    def close(self) -> None:
        self._dead = True                     # later frames are not sent
        try:
            self.proc.stdin.close()           # the child sees the end of its input and exits
        except OSError:
            pass
        try:
            self.proc.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait(timeout=1.0)


def main() -> None:
    """The child: publish the frames read from stdin until it closes."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)      # a Ctrl-C reaches the driver; the child ends with its pipe
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, JointState
    names = sys.argv[1].split(",")
    rclpy.init(args=sys.argv, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("mp4_driver_state")
    args = (names, node.create_publisher(JointState, "joint_states", 10), node.create_publisher(Imu, "imu/data", 10),
            JointState, Imu, Time)
    fd, buf, n = sys.stdin.fileno(), b"", FRAME.size
    try:
        while True:
            data = os.read(fd, 65536)
            if not data:
                break
            buf += data
            k = len(buf) // n * n
            for i in range(0, k, n):
                publish_frame(buf[i:i + n], *args)
            buf = buf[k:]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
