import struct

import rclpy
from livox_ros_driver2.msg import CustomMsg
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class DirectLivoxPointCloud(Node):
    def __init__(self) -> None:
        super().__init__("direct_livox_pointcloud")
        self.declare_parameter("input_topic", "/livox/lidar")
        self.declare_parameter("output_topic", "/sensing/lidar/top/pointcloud_direct")

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value

        self.pub = self.create_publisher(PointCloud2, output_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            CustomMsg, input_topic, self._on_livox_msg, qos_profile_sensor_data
        )

    def _on_livox_msg(self, msg: CustomMsg) -> None:
        cloud = PointCloud2()
        cloud.header = msg.header
        cloud.height = 1
        cloud.width = len(msg.points)
        cloud.is_bigendian = False
        cloud.is_dense = False
        cloud.point_step = 16
        cloud.row_step = cloud.point_step * cloud.width
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        ]

        data = bytearray(cloud.row_step)
        for index, point in enumerate(msg.points):
            struct.pack_into(
                "<ffff",
                data,
                index * cloud.point_step,
                point.x,
                point.y,
                point.z,
                float(point.reflectivity),
            )
        cloud.data = bytes(data)
        self.pub.publish(cloud)


def main() -> None:
    rclpy.init()
    node = DirectLivoxPointCloud()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
