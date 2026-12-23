import argparse
import os
from dataclasses import dataclass

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseWithCovarianceStamped


@dataclass
class TopicSpec:
    name: str
    msg_type: type


TOPICS = [
    TopicSpec("/sensing/lidar/top/pointcloud", PointCloud2),
    TopicSpec("/localization/loam/registered_scan", PointCloud2),
    TopicSpec(
        "/localization/pose_estimator/ndt_pose_with_covariance",
        PoseWithCovarianceStamped,
    ),
    TopicSpec("/localization/odometry", Odometry),
    TopicSpec("/localization/kinematic_state", Odometry),
]


class MsgLatencyChecker(Node):
    def __init__(self, once: bool) -> None:
        super().__init__("check_msg_latency")
        self.once = once
        self.samples = {}
        self.subscriptions_by_topic = []
        for spec in TOPICS:
            sub = self.create_subscription(
                spec.msg_type,
                spec.name,
                lambda msg, topic=spec.name: self._on_msg(topic, msg),
                qos_profile_sensor_data,
            )
            self.subscriptions_by_topic.append(sub)

    def _on_msg(self, topic: str, msg) -> None:
        now = self.get_clock().now()
        stamp = msg.header.stamp
        stamp_sec = stamp.sec + stamp.nanosec / 1e9
        now_sec = now.nanoseconds / 1e9
        latency_sec = now_sec - stamp_sec
        self.samples[topic] = {
            "stamp_sec": stamp_sec,
            "stamp": f"{stamp.sec}.{stamp.nanosec:09d}",
            "node_now_sec": now_sec,
            "latency_sec": latency_sec,
            "frame_id": msg.header.frame_id,
        }
        print(
            f"{topic} stamp={stamp.sec}.{stamp.nanosec:09d} "
            f"node_now={now_sec:.9f} latency_sec={latency_sec:.3f} "
            f"frame_id={msg.header.frame_id}",
            flush=True,
        )


def format_summary(node: MsgLatencyChecker) -> str:
    now_sec = node.get_clock().now().nanoseconds / 1e9
    lines = [
        "ROS message latency summary",
        f"current_ros_time_sec: {now_sec:.9f}",
        "",
    ]
    for spec in TOPICS:
        sample = node.samples.get(spec.name)
        if sample is None:
            lines.append(f"{spec.name}: no sample received")
            continue
        lines.append(
            f"{spec.name}: stamp={sample['stamp']} "
            f"latency_sec={sample['latency_sec']:.3f} "
            f"frame_id={sample['frame_id']}"
        )
    return "\n".join(lines) + "\n"


def main() -> None:
    os.environ.setdefault("ROS_DOMAIN_ID", "42")

    parser = argparse.ArgumentParser()
    parser.add_argument("--once", action="store_true", help="Exit after one sample per topic.")
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--output", default="")
    args = parser.parse_args()

    rclpy.init()
    node = MsgLatencyChecker(once=args.once)
    deadline = node.get_clock().now().nanoseconds / 1e9 + args.timeout
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            now_sec = node.get_clock().now().nanoseconds / 1e9
            if args.once and len(node.samples) >= len(TOPICS):
                break
            if now_sec >= deadline:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        summary = format_summary(node)
        if args.output:
            with open(args.output, "w", encoding="utf-8") as output_file:
                output_file.write(summary)
        else:
            print(summary, end="")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
