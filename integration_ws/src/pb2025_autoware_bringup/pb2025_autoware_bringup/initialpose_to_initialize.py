import rclpy
from autoware_localization_msgs.srv import InitializeLocalization
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


class InitialPoseToInitialize(Node):
    def __init__(self) -> None:
        super().__init__("initialpose_to_initialize")

        self.declare_parameter("input_topic", "/initialpose")
        self.declare_parameter("initialize_service", "/localization/initialize")
        self.declare_parameter("default_frame_id", "map")
        self.declare_parameter("method", int(InitializeLocalization.Request.AUTO))

        input_topic = self.get_parameter("input_topic").value
        service_name = self.get_parameter("initialize_service").value
        self.default_frame_id = self.get_parameter("default_frame_id").value
        self.method = int(self.get_parameter("method").value)

        self.client = self.create_client(InitializeLocalization, service_name)
        self.sub = self.create_subscription(
            PoseWithCovarianceStamped, input_topic, self._on_initialpose, 10
        )
        self.pending = []
        self.timer = self.create_timer(0.2, self._check_pending)

    def _on_initialpose(self, msg: PoseWithCovarianceStamped) -> None:
        if not self.client.service_is_ready():
            self.get_logger().warn("initialize service is not ready")
            return

        if not msg.header.frame_id:
            msg.header.frame_id = self.default_frame_id

        request = InitializeLocalization.Request()
        request.pose_with_covariance = [msg]
        request.method = self.method
        self.pending.append(self.client.call_async(request))
        self.get_logger().info("sent initial pose to /localization/initialize")

    def _check_pending(self) -> None:
        remaining = []
        for future in self.pending:
            if not future.done():
                remaining.append(future)
                continue

            try:
                response = future.result()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"initialize service call failed: {exc}")
                continue

            status = response.status
            if status.success:
                self.get_logger().info("localization initialized")
            else:
                self.get_logger().warn(
                    f"localization initialize rejected: code={status.code} message={status.message}"
                )
        self.pending = remaining


def main() -> None:
    rclpy.init()
    node = InitialPoseToInitialize()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
