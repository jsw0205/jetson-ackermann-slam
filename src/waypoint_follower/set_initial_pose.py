#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__("initial_pose_publisher")

        self.pub = self.create_publisher(
            PoseWithCovarianceStamped,
            "/initialpose",
            10
        )

        self.sent_count = 0
        self.timer = self.create_timer(0.5, self.publish_pose)

    def publish_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.pose.pose.position.x = 15.7469
        msg.pose.pose.position.y = -26.5959
        msg.pose.pose.position.z = 0.0

        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = 0.847035
        msg.pose.pose.orientation.w = 0.531537

        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.068

        self.pub.publish(msg)
        self.sent_count += 1

        self.get_logger().info(
            f"initial pose sent {self.sent_count}/3"
        )

        if self.sent_count >= 3:
            rclpy.shutdown()


def main():
    rclpy.init()
    node = InitialPosePublisher()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
