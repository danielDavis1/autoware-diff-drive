import math

import rclpy
from autoware_control_msgs.msg import Control
from geometry_msgs.msg import Twist
from rclpy.node import Node


class ControlToCmdVel(Node):
    def __init__(self) -> None:
        super().__init__("control_to_cmd_vel")

        self.declare_parameter("input_topic", "/control/command/control_cmd")
        self.declare_parameter("output_topic", "/cmd_vel")
        self.declare_parameter("wheelbase", 0.55)
        self.declare_parameter("max_linear_velocity", 2.0)
        self.declare_parameter("max_angular_velocity", 1.5)
        self.declare_parameter("publish_zero_when_stopped", True)

        input_topic = self.get_parameter("input_topic").get_parameter_value().string_value
        output_topic = self.get_parameter("output_topic").get_parameter_value().string_value

        self._wheelbase = self.get_parameter("wheelbase").value
        self._max_linear_velocity = self.get_parameter("max_linear_velocity").value
        self._max_angular_velocity = self.get_parameter("max_angular_velocity").value
        self._publish_zero_when_stopped = self.get_parameter("publish_zero_when_stopped").value

        self._pub = self.create_publisher(Twist, output_topic, 10)
        self._sub = self.create_subscription(Control, input_topic, self._on_control, 10)

        self.get_logger().info(
            f"Bridging {input_topic} -> {output_topic} "
            f"(wheelbase={self._wheelbase:.3f} m, vmax={self._max_linear_velocity:.2f} m/s)"
        )

    def _on_control(self, msg: Control) -> None:
        velocity = float(msg.longitudinal.velocity)
        steering = float(msg.lateral.steering_tire_angle)

        if abs(velocity) < 1.0e-3 and self._publish_zero_when_stopped:
            angular = 0.0
        else:
            angular = 0.0 if abs(self._wheelbase) < 1.0e-6 else velocity * math.tan(steering) / self._wheelbase

        if abs(angular) > self._max_angular_velocity > 0.0:
            scale = self._max_angular_velocity / abs(angular)
            velocity *= scale
            angular *= scale

        cmd = Twist()
        cmd.linear.x = max(min(velocity, self._max_linear_velocity), -self._max_linear_velocity)
        cmd.angular.z = max(min(angular, self._max_angular_velocity), -self._max_angular_velocity)
        self._pub.publish(cmd)


def main() -> None:
    rclpy.init()
    node = ControlToCmdVel()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
