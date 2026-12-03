"""Map a generic Xbox-compatible joystick to Twist commands."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy


class XboxNode(Node):
    """Publish ``/cmd_vel`` while a joystick is being actively used."""

    def __init__(self):
        super().__init__('xbox_node')

        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('axis_linear', 1)
        self.declare_parameter('axis_angular', 2)
        self.declare_parameter('scale_linear', 0.3)
        self.declare_parameter('scale_angular', 0.8)
        self.declare_parameter('deadzone', 0.10)
        self.declare_parameter('release_timeout', 0.3)
        self.declare_parameter('joy_timeout', 0.5)

        self._joy_topic = str(self.get_parameter('joy_topic').value)
        self._cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self._axis_linear = int(self.get_parameter('axis_linear').value)
        self._axis_angular = int(self.get_parameter('axis_angular').value)
        self._scale_linear = float(self.get_parameter('scale_linear').value)
        self._scale_angular = float(self.get_parameter('scale_angular').value)
        self._deadzone = abs(float(self.get_parameter('deadzone').value))
        self._release_timeout_ns = int(
            float(self.get_parameter('release_timeout').value) * 1_000_000_000
        )
        self._joy_timeout_ns = int(
            float(self.get_parameter('joy_timeout').value) * 1_000_000_000
        )

        if self._axis_linear < 0 or self._axis_angular < 0:
            raise ValueError('axis indexes must be non-negative')
        if self._scale_linear < 0.0 or self._scale_angular < 0.0:
            raise ValueError('scale parameters must be non-negative')

        self._last_joy_time_ns = None
        self._last_motion_time_ns = None
        self._manual_active = False
        self._linear_axis_value = 0.0
        self._angular_axis_value = 0.0
        self._last_offline_log_ns = None
        self._bad_axes_logged = False

        self._cmd_pub = self.create_publisher(Twist, self._cmd_vel_topic, 10)
        self._joy_sub = self.create_subscription(
            Joy,
            self._joy_topic,
            self._joy_callback,
            10,
        )
        self._control_timer = self.create_timer(0.05, self._control_loop)

        self.get_logger().info(
            f'Xbox node started: {self._joy_topic} -> {self._cmd_vel_topic}, '
            f'axes=({self._axis_linear}, {self._axis_angular}), '
            f'scales=({self._scale_linear}, {self._scale_angular}), '
            f'deadzone={self._deadzone:.2f}'
        )

    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    def _joy_callback(self, msg: Joy):
        now_ns = self._now_ns()
        self._last_joy_time_ns = now_ns

        required_axis = max(self._axis_linear, self._axis_angular)
        if required_axis >= len(msg.axes):
            if not self._bad_axes_logged:
                self.get_logger().warning(
                    f'Joystick has only {len(msg.axes)} axes, but axis '
                    f'{required_axis} is required; ignoring command.'
                )
                self._bad_axes_logged = True
            self._linear_axis_value = 0.0
            self._angular_axis_value = 0.0
            return

        self._bad_axes_logged = False
        self._linear_axis_value = float(msg.axes[self._axis_linear])
        self._angular_axis_value = float(msg.axes[self._axis_angular])

    def _publish_velocity(self):
        linear_input = self._linear_axis_value
        angular_input = self._angular_axis_value

        if abs(linear_input) < self._deadzone:
            linear_input = 0.0
        if abs(angular_input) < self._deadzone:
            angular_input = 0.0

        cmd = Twist()
        # This gamepad reports stick-up as positive on axes[1].
        cmd.linear.x = linear_input * self._scale_linear
        # This gamepad reports stick-right as negative on axes[2].
        cmd.angular.z = -angular_input * self._scale_angular
        self._cmd_pub.publish(cmd)

    def _publish_zero(self):
        self._cmd_pub.publish(Twist())

    def _control_loop(self):
        now_ns = self._now_ns()

        if self._last_joy_time_ns is None:
            return

        if now_ns - self._last_joy_time_ns > self._joy_timeout_ns:
            if self._manual_active:
                self._manual_active = False
                self.get_logger().warning(
                    'Joystick input timed out; stopping manual command publishing.'
                )
            elif (
                self._last_offline_log_ns is None
                or now_ns - self._last_offline_log_ns >= 2_000_000_000
            ):
                self.get_logger().warning('Joystick is offline; waiting for /joy.')
                self._last_offline_log_ns = now_ns
            return

        moving = (
            abs(self._linear_axis_value) > self._deadzone
            or abs(self._angular_axis_value) > self._deadzone
        )

        if moving:
            self._manual_active = True
            self._last_motion_time_ns = now_ns
            self._publish_velocity()
            return

        if not self._manual_active:
            return

        if (
            self._last_motion_time_ns is not None
            and now_ns - self._last_motion_time_ns <= self._release_timeout_ns
        ):
            # Keep the robot stopped during the short release window, then
            # stop publishing so the automatic controller can take over.
            self._publish_zero()
            return

        self._manual_active = False
        self.get_logger().info('Joystick released; stopped publishing /cmd_vel.')


def main(args=None):
    rclpy.init(args=args)
    node = XboxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
