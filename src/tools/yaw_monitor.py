#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class YawMonitor(Node):

    def __init__(self):
        super().__init__('yaw_monitor')

        self.subscription = self.create_subscription(
            Imu,
            '/handsfree/imu',
            self.imu_callback,
            10
        )

        self.get_logger().info("Yaw Monitor Started")

    def imu_callback(self, msg):

        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)

        yaw_rad = math.atan2(siny_cosp, cosy_cosp)
        yaw_deg = math.degrees(yaw_rad)

        print(f"\rYaw : {yaw_deg:8.2f} deg", end="")


def main(args=None):

    rclpy.init(args=args)

    node = YawMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
