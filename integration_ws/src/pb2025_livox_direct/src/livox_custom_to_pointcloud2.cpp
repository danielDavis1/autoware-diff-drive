#include <cstdint>
#include <cstring>
#include <string>

#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace
{
sensor_msgs::msg::PointField make_field(
  const std::string & name, const uint32_t offset, const uint8_t datatype)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

void write_float(std::vector<uint8_t> & data, const size_t offset, const float value)
{
  std::memcpy(data.data() + offset, &value, sizeof(float));
}
}  // namespace

class LivoxCustomToPointCloud2 : public rclcpp::Node
{
public:
  LivoxCustomToPointCloud2() : Node("livox_custom_to_pointcloud2")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/livox/lidar");
    const auto output_topic =
      declare_parameter<std::string>("output_topic", "/sensing/lidar/top/pointcloud_direct");

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, rclcpp::SensorDataQoS());
    sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic, rclcpp::SensorDataQoS(),
      [this](const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr msg) { convert(*msg); });
  }

private:
  void convert(const livox_ros_driver2::msg::CustomMsg & msg)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = msg.header;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(msg.points.size());
    cloud.is_bigendian = false;
    cloud.is_dense = false;
    cloud.point_step = 16;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.fields = {
      make_field("x", 0, sensor_msgs::msg::PointField::FLOAT32),
      make_field("y", 4, sensor_msgs::msg::PointField::FLOAT32),
      make_field("z", 8, sensor_msgs::msg::PointField::FLOAT32),
      make_field("intensity", 12, sensor_msgs::msg::PointField::FLOAT32),
    };
    cloud.data.resize(cloud.row_step);

    for (size_t i = 0; i < msg.points.size(); ++i) {
      const auto & point = msg.points[i];
      const size_t offset = i * cloud.point_step;
      write_float(cloud.data, offset + 0, point.x);
      write_float(cloud.data, offset + 4, point.y);
      write_float(cloud.data, offset + 8, point.z);
      write_float(cloud.data, offset + 12, static_cast<float>(point.reflectivity));
    }

    pub_->publish(cloud);
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxCustomToPointCloud2>());
  rclcpp::shutdown();
  return 0;
}
