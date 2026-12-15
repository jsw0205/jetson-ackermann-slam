#!/usr/bin/env python3

import csv
import time
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class YawRateLogger(Node):

    def __init__(self):
        super().__init__('yaw_rate_logger')

        self.start_time = time.time()

        self.csv_file = open(
            'yaw_rate_log.csv',
            'w',
            newline=''
        )

        self.csv_writer = csv.writer(self.csv_file)

        self.csv_writer.writerow([
            'elapsed_time_sec',
            'yaw_rate_rad_s',
            'yaw_rate_deg_s'
        ])

        self.subscription = self.create_subscription(
            Imu,
            '/handsfree/imu',
            self.imu_callback,
            10
        )

        self.get_logger().info(
            'Yaw Rate Logger Started'
        )

    def imu_callback(self, msg):

        elapsed = time.time() - self.start_time

        yaw_rate_rad = msg.angular_velocity.z

        yaw_rate_deg = math.degrees(
            yaw_rate_rad
        )

        print(
            f"\rTime:{elapsed:8.2f}s "
            f"YawRate:{yaw_rate_rad: .6f} rad/s "
            f"({yaw_rate_deg: .2f} deg/s)",
            end=''
        )

        self.csv_writer.writerow([
            elapsed,
            yaw_rate_rad,
            yaw_rate_deg
        ])

        self.csv_file.flush()

    def destroy_node(self):

        self.csv_file.close()

        super().destroy_node()


def main(args=None):

    rclpy.init(args=args)

    node = YawRateLogger()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
