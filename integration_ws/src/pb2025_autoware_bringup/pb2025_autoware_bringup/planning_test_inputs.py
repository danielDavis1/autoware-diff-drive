import rclpy
from autoware_perception_msgs.msg import PredictedObjects, TrafficLightGroupArray
from autoware_vehicle_msgs.msg import (
    ControlModeReport,
    GearReport,
    SteeringReport,
    VelocityReport,
)
from geometry_msgs.msg import AccelWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2


class PlanningTestInputs(Node):
    def __init__(self) -> None:
        super().__init__("planning_test_inputs")

        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("occupancy_rate", 2.0)
        self.declare_parameter("input_odom_topic", "/odom")
        self.declare_parameter("use_odom_velocity", False)
        self.declare_parameter("max_odom_age", 1.0)
        self.declare_parameter("control_mode", int(ControlModeReport.MANUAL))
        self.declare_parameter("gear", int(GearReport.DRIVE))
        self.declare_parameter("longitudinal_velocity", 0.0)
        self.declare_parameter("steering_tire_angle", 0.0)
        self.declare_parameter("publish_perception_objects", True)
        self.declare_parameter("publish_obstacle_pointcloud", True)
        self.declare_parameter("publish_traffic_lights", True)
        self.declare_parameter("publish_occupancy_grid", True)

        self.base_frame = self.get_parameter("base_frame").value
        self.map_frame = self.get_parameter("map_frame").value
        input_odom_topic = self.get_parameter("input_odom_topic").value
        publish_rate = float(self.get_parameter("publish_rate").value)
        occupancy_rate = float(self.get_parameter("occupancy_rate").value)
        self.use_odom_velocity = bool(self.get_parameter("use_odom_velocity").value)
        self.max_odom_age = float(self.get_parameter("max_odom_age").value)
        self.control_mode = int(self.get_parameter("control_mode").value)
        self.gear = int(self.get_parameter("gear").value)
        self.longitudinal_velocity = float(
            self.get_parameter("longitudinal_velocity").value
        )
        self.steering_tire_angle = float(self.get_parameter("steering_tire_angle").value)
        self.publish_perception_objects = bool(
            self.get_parameter("publish_perception_objects").value
        )
        self.publish_obstacle_pointcloud = bool(
            self.get_parameter("publish_obstacle_pointcloud").value
        )
        self.publish_traffic_lights = bool(
            self.get_parameter("publish_traffic_lights").value
        )
        self.publish_occupancy_grid = bool(
            self.get_parameter("publish_occupancy_grid").value
        )

        self.velocity_pub = self.create_publisher(
            VelocityReport, "/vehicle/status/velocity_status", 10
        )
        self.steering_pub = self.create_publisher(
            SteeringReport, "/vehicle/status/steering_status", 10
        )
        self.gear_pub = self.create_publisher(GearReport, "/vehicle/status/gear_status", 10)
        self.control_mode_pub = self.create_publisher(
            ControlModeReport, "/vehicle/status/control_mode", 10
        )
        self.accel_pub = self.create_publisher(
            AccelWithCovarianceStamped, "/localization/acceleration", 10
        )
        self.objects_pub = (
            self.create_publisher(
                PredictedObjects, "/perception/object_recognition/objects", 10
            )
            if self.publish_perception_objects
            else None
        )
        self.obstacle_pointcloud_pub = (
            self.create_publisher(
                PointCloud2, "/perception/obstacle_segmentation/pointcloud", 10
            )
            if self.publish_obstacle_pointcloud
            else None
        )
        self.traffic_lights_pub = (
            self.create_publisher(
                TrafficLightGroupArray,
                "/perception/traffic_light_recognition/traffic_signals",
                10,
            )
            if self.publish_traffic_lights
            else None
        )
        self.occupancy_pub = (
            self.create_publisher(
                OccupancyGrid, "/perception/occupancy_grid_map/map", 10
            )
            if self.publish_occupancy_grid
            else None
        )

        self.fast_timer = self.create_timer(1.0 / max(publish_rate, 0.1), self._publish_fast)
        self.occupancy_timer = (
            self.create_timer(1.0 / max(occupancy_rate, 0.1), self._publish_occupancy)
            if self.publish_occupancy_grid
            else None
        )
        self.latest_odom: Odometry | None = None
        self.odom_sub = (
            self.create_subscription(Odometry, input_odom_topic, self._on_odom, 10)
            if self.use_odom_velocity
            else None
        )
        self.get_logger().warn("publishing test-only Autoware planning inputs")

    def _on_odom(self, msg: Odometry) -> None:
        self.latest_odom = msg

    def _publish_fast(self) -> None:
        now = self.get_clock().now().to_msg()
        longitudinal_velocity = self.longitudinal_velocity
        heading_rate = 0.0
        if self.use_odom_velocity and self.latest_odom is not None:
            age = (
                self.get_clock().now() - Time.from_msg(self.latest_odom.header.stamp)
            ).nanoseconds / 1e9
            if age <= self.max_odom_age:
                longitudinal_velocity = self.latest_odom.twist.twist.linear.x
                heading_rate = self.latest_odom.twist.twist.angular.z

        velocity = VelocityReport()
        velocity.header.stamp = now
        velocity.header.frame_id = self.base_frame
        velocity.longitudinal_velocity = longitudinal_velocity
        velocity.lateral_velocity = 0.0
        velocity.heading_rate = heading_rate
        self.velocity_pub.publish(velocity)

        steering = SteeringReport()
        steering.stamp = now
        steering.steering_tire_angle = self.steering_tire_angle
        self.steering_pub.publish(steering)

        gear = GearReport()
        gear.stamp = now
        gear.report = self.gear
        self.gear_pub.publish(gear)

        control_mode = ControlModeReport()
        control_mode.stamp = now
        control_mode.mode = self.control_mode
        self.control_mode_pub.publish(control_mode)

        accel = AccelWithCovarianceStamped()
        accel.header.stamp = now
        accel.header.frame_id = self.base_frame
        self.accel_pub.publish(accel)

        if self.objects_pub is not None:
            objects = PredictedObjects()
            objects.header.stamp = now
            objects.header.frame_id = self.map_frame
            self.objects_pub.publish(objects)

        if self.obstacle_pointcloud_pub is not None:
            obstacle_pointcloud = PointCloud2()
            obstacle_pointcloud.header.stamp = now
            obstacle_pointcloud.header.frame_id = self.map_frame
            self.obstacle_pointcloud_pub.publish(obstacle_pointcloud)

        if self.traffic_lights_pub is not None:
            traffic_lights = TrafficLightGroupArray()
            traffic_lights.stamp = now
            self.traffic_lights_pub.publish(traffic_lights)

    def _publish_occupancy(self) -> None:
        occupancy = OccupancyGrid()
        occupancy.header.stamp = self.get_clock().now().to_msg()
        occupancy.header.frame_id = self.map_frame
        occupancy.info.resolution = 1.0
        occupancy.info.width = 1
        occupancy.info.height = 1
        occupancy.info.origin.position.x = -100.0
        occupancy.info.origin.position.y = -100.0
        occupancy.info.origin.orientation.w = 1.0
        occupancy.data = [0]
        if self.occupancy_pub is not None:
            self.occupancy_pub.publish(occupancy)


def main() -> None:
    rclpy.init()
    node = PlanningTestInputs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
