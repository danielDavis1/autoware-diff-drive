import math
import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


class PointCloudToAutowareXYZIRC(Node):
    def __init__(self) -> None:
        super().__init__("pointcloud_to_autoware_xyzirc")
        self.declare_parameter("input_topic", "/sensing/lidar/top/pointcloud")
        self.declare_parameter("output_topic", "/sensing/lidar/concatenated/pointcloud")
        self.declare_parameter("default_channel", 0)
        self.declare_parameter("default_return_type", 0)

        self.default_channel = int(self.get_parameter("default_channel").value)
        self.default_return_type = int(self.get_parameter("default_return_type").value)
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value

        self.pub = self.create_publisher(PointCloud2, output_topic, qos_profile_sensor_data)
        self.sub = self.create_subscription(
            PointCloud2, input_topic, self._on_pointcloud, qos_profile_sensor_data
        )

    def _on_pointcloud(self, msg: PointCloud2) -> None:
        offsets = {field.name: field.offset for field in msg.fields}
        types = {field.name: field.datatype for field in msg.fields}
        for name in ("x", "y", "z"):
            if name not in offsets or types[name] != PointField.FLOAT32:
                self.get_logger().warn(f"input pointcloud missing FLOAT32 field: {name}")
                return

        intensity_offset = offsets.get("intensity")
        intensity_type = types.get("intensity")
        channel_offset = offsets.get("channel", offsets.get("ring", offsets.get("line")))
        channel_type = types.get("channel", types.get("ring", types.get("line")))
        return_offset = offsets.get("return_type", offsets.get("tag"))
        return_type = types.get("return_type", types.get("tag"))

        cloud = PointCloud2()
        cloud.header = msg.header
        cloud.height = 1
        cloud.width = msg.width * msg.height
        cloud.is_bigendian = False
        cloud.is_dense = msg.is_dense
        cloud.point_step = 16
        cloud.row_step = cloud.point_step * cloud.width
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.UINT8, count=1),
            PointField(name="return_type", offset=13, datatype=PointField.UINT8, count=1),
            PointField(name="channel", offset=14, datatype=PointField.UINT16, count=1),
        ]

        data = bytearray(cloud.row_step)
        input_data = msg.data
        for index in range(cloud.width):
            in_offset = index * msg.point_step
            out_offset = index * cloud.point_step
            x = struct.unpack_from("<f", input_data, in_offset + offsets["x"])[0]
            y = struct.unpack_from("<f", input_data, in_offset + offsets["y"])[0]
            z = struct.unpack_from("<f", input_data, in_offset + offsets["z"])[0]
            intensity = self._read_intensity(input_data, in_offset, intensity_offset, intensity_type)
            return_value = self._read_uint(input_data, in_offset, return_offset, return_type)
            channel = self._read_uint(input_data, in_offset, channel_offset, channel_type)

            struct.pack_into(
                "<fffBBH",
                data,
                out_offset,
                x,
                y,
                z,
                intensity,
                return_value if return_value is not None else self.default_return_type,
                channel if channel is not None else self.default_channel,
            )
        cloud.data = bytes(data)
        self.pub.publish(cloud)

    @staticmethod
    def _read_uint(data, base_offset, field_offset, datatype):
        if field_offset is None:
            return None
        if datatype == PointField.UINT8:
            return data[base_offset + field_offset]
        if datatype == PointField.UINT16:
            return struct.unpack_from("<H", data, base_offset + field_offset)[0]
        return None

    @staticmethod
    def _read_intensity(data, base_offset, field_offset, datatype):
        if field_offset is None:
            return 0
        if datatype == PointField.UINT8:
            return data[base_offset + field_offset]
        if datatype == PointField.FLOAT32:
            value = struct.unpack_from("<f", data, base_offset + field_offset)[0]
            if not math.isfinite(value):
                return 0
            return max(0, min(255, int(value)))
        return 0


def main() -> None:
    rclpy.init()
    node = PointCloudToAutowareXYZIRC()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
