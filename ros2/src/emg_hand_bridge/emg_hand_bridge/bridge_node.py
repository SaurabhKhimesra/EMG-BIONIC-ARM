"""ROS 2 node that puts the hand's telemetry on the graph.

This is a read only bridge. The firmware transmits and never listens, so
there is no command topic here and nothing in ROS can drive the servos. If
you want that you need a receive path in main.c first.

The fingers are driven by hobby servos with no position feedback, so
/joint_states carries the commanded pose, worked out by running the same
thresholds the firmware runs. It is where the fingers were told to go, not a
measurement of where they are.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String, UInt16

from .gestures import GestureLatch, JOINT_NAMES, pose_radians
from .protocol import SampleStream


class EmgHandBridge(Node):

    def __init__(self):
        super().__init__("emg_hand_bridge")

        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("frame_id", "hand_base")
        self.declare_parameter("poll_period", 0.02)
        # Point this at a text file of captured "adc_res=" lines to run the
        # node with no board attached.
        self.declare_parameter("replay_file", "")

        self._frame_id = self.get_parameter("frame_id").value
        self._stream = SampleStream()
        self._latch = GestureLatch()

        self._emg_pub = self.create_publisher(UInt16, "emg_raw", 10)
        self._gesture_pub = self.create_publisher(String, "gesture", 10)
        self._joint_pub = self.create_publisher(JointState, "joint_states", 10)

        replay = self.get_parameter("replay_file").value
        self._source = self._open_replay(replay) if replay else self._open_serial()

        period = self.get_parameter("poll_period").value
        self._timer = self.create_timer(period, self._poll)

    def _open_serial(self):
        port = self.get_parameter("port").value
        baud = self.get_parameter("baud").value
        try:
            import serial
        except ImportError:
            raise RuntimeError(
                "pyserial is not installed; install it or set replay_file"
            )
        handle = serial.Serial(port, baud, timeout=0)
        self.get_logger().info(f"reading {port} at {baud}")
        return handle

    def _open_replay(self, path):
        self.get_logger().info(f"replaying {path}")
        return open(path, "rb")

    def _poll(self):
        chunk = self._source.read(4096)
        if not chunk:
            return
        for count in self._stream.feed(chunk):
            self._publish(count)

    def _publish(self, count):
        stamp = self.get_clock().now().to_msg()

        self._emg_pub.publish(UInt16(data=count))

        gesture = self._latch.update(count)
        self._gesture_pub.publish(String(data=gesture))

        joints = JointState()
        joints.header.stamp = stamp
        joints.header.frame_id = self._frame_id
        joints.name = list(JOINT_NAMES)
        joints.position = list(pose_radians(gesture))
        self._joint_pub.publish(joints)

    def destroy_node(self):
        source = getattr(self, "_source", None)
        if source is not None:
            source.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EmgHandBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
