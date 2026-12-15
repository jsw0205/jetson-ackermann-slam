#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

class YawRateMonitor(Node):

    def __init__(self):
        super().__init__('yaw_rate_monitor')

        self.subscription = self.create_subscription(
            Imu,
            '/handsfree/imu',
            self.callback,
            10
        )

        self.get_logger().info("Yaw Rate Monitor Started")

    def callback(self, msg):

        yaw_rate = msg.angular_velocity.z

        print(
            f"\rYaw Rate : {yaw_rate: .6f} rad/s",
            end=""
        )

def main(args=None):

    rclpy.init(args=args)

    node = YawRateMonitor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
