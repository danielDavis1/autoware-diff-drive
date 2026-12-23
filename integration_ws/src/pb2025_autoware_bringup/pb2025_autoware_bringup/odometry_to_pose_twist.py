import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time


class OdometryToPoseTwist(Node):
    def __init__(self) -> None:
        super().__init__("odometry_to_pose_twist")

        self.declare_parameter("input_odom_topic", "/localization/odometry")
        self.declare_parameter(
            "output_pose_topic", "/localization/odometry/pose_with_covariance"
        )
        self.declare_parameter(
            "output_twist_topic", "/localization/odometry/twist_with_covariance"
        )
        self.declare_parameter("republish_frequency", 20.0)
        self.declare_parameter("max_republish_age", 1.0)

        input_odom_topic = self.get_parameter("input_odom_topic").value
        output_pose_topic = self.get_parameter("output_pose_topic").value
        output_twist_topic = self.get_parameter("output_twist_topic").value
        republish_frequency = self.get_parameter("republish_frequency").value

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, output_pose_topic, 10)
        self.twist_pub = self.create_publisher(TwistWithCovarianceStamped, output_twist_topic, 10)
        self.sub = self.create_subscription(Odometry, input_odom_topic, self._on_odom, 10)
        self.latest_odom: Odometry | None = None
        self.timer = self.create_timer(1.0 / republish_frequency, self._republish_latest)

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg
        self._publish_pose_twist(msg, refresh_stamp=False)

    def _republish_latest(self) -> None:
        if self.latest_odom is None:
            return

        stamp = self.latest_odom.header.stamp
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
        max_republish_age = self.get_parameter("max_republish_age").value
        if age > max_republish_age:
            return

        self._publish_pose_twist(self.latest_odom, refresh_stamp=True)

    def _publish_pose_twist(self, msg: Odometry, refresh_stamp: bool) -> None:
        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header = msg.header
        if refresh_stamp:
            pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.pose = msg.pose
        self.pose_pub.publish(pose_msg)

        twist_msg = TwistWithCovarianceStamped()
        twist_msg.header = msg.header
        if msg.child_frame_id:
            twist_msg.header.frame_id = msg.child_frame_id
        if refresh_stamp:
            twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.twist = msg.twist
        self.twist_pub.publish(twist_msg)


def main() -> None:
    rclpy.init()
    node = OdometryToPoseTwist()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
