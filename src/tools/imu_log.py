#!/usr/bin/env python3

import csv
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

def quat_to_yaw(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z))

class ImuYawLogger(Node):
    def __init__(self):
        super().__init__("imu_yaw_logger")
        self.start_time = self.get_clock().now()
        self.start_yaw = None

        self.f = open("imu_yaw_log.csv", "w", newline="")
        self.writer = csv.writer(self.f)
        self.writer.writerow(["time_sec", "yaw_deg", "yaw_delta_deg", "gyro_z"])

        self.sub = self.create_subscription(Imu, "/handsfree/imu", self.cb, 10)
        self.get_logger().info("imu yaw logger started")

    def cb(self, msg):
        now = self.get_clock().now()
        t = (now - self.start_time).nanoseconds * 1e-9

        yaw = quat_to_yaw(msg.orientation)

        if self.start_yaw is None:
            self.start_yaw = yaw

        dyaw = math.atan2(
            math.sin(yaw - self.start_yaw),
            math.cos(yaw - self.start_yaw)
        )

        self.writer.writerow([
            f"{t:.3f}",
            f"{math.degrees(yaw):.3f}",
            f"{math.degrees(dyaw):.3f}",
            f"{msg.angular_velocity.z:.6f}",
        ])
        self.f.flush()

def main():
    rclpy.init()
    node = ImuYawLogger()
    rclpy.spin(node)
    node.f.close()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()