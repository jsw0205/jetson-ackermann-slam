#!/usr/bin/env python3

import math
import struct
import can
import csv
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

CAN_IF = "can0"
ENC_CAN_ID = 0x210

WHEEL_RADIUS = 0.0316
ENCODER_CPR = 1320


def diff_i32(now, prev):
    d = now - prev
    if d > 2147483647:
        d -= 4294967296
    elif d < -2147483648:
        d += 4294967296
    return d


class EncoderOdomNode(Node):
    def __init__(self):
        super().__init__("encoder_odom_node")

        self.bus = can.interface.Bus(
            channel=CAN_IF,
            interface="socketcan"
        )

        self.odom_pub = self.create_publisher(Odometry, "/wheel/odom", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.imu_sub = self.create_subscription(
            Imu,
            "/handsfree/imu",
            self.imu_callback,
            10
        )

        self.prev_left = None
        self.prev_right = None
        self.prev_time = None
        
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.imu_wz = 0.0
        self.m_per_count = 2.0 * math.pi * WHEEL_RADIUS / ENCODER_CPR
        self.imu_log = open("/root/ros2_ws/imu_log.csv", "w", newline="")
        self.imu_writer = csv.writer(self.imu_log)
        self.imu_writer.writerow(["time", "gyro_z", "acc_x", "acc_y"])
        self.timer = self.create_timer(0.005, self.update)

        self.get_logger().info("encoder odom node started with CAN")

    def imu_callback(self, msg):
        self.imu_wz = msg.angular_velocity.z

        t = self.get_clock().now().nanoseconds * 1e-9
        gyro_z = msg.angular_velocity.z
        acc_x = msg.linear_acceleration.x
        acc_y = msg.linear_acceleration.y

        self.imu_writer.writerow([t, gyro_z, acc_x, acc_y])

    def update(self):
        try:
            msg = self.bus.recv(timeout=0.001)
        except can.CanError as e:
            self.get_logger().error(f"CAN recv error: {e}")
            return

        if msg is None:
            return

        if msg.arbitration_id != ENC_CAN_ID:
            return

        if len(msg.data) != 8:
            return

        try:
            left, right = struct.unpack("<ii", msg.data)
        except struct.error:
            return

        now = self.get_clock().now()

        if self.prev_left is None:
            self.prev_left = left
            self.prev_right = right
            self.prev_time = now
            return

        dt = (now - self.prev_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return

        dl_count = diff_i32(left, self.prev_left)
        dr_count = diff_i32(right, self.prev_right)

        self.prev_left = left
        self.prev_right = right
        self.prev_time = now

        dl = -dl_count * self.m_per_count
        dr = dr_count * self.m_per_count

        ds = (dr + dl) * 0.5

        wz = self.imu_wz



        if abs(ds) < 0.0005 and abs(wz) < 0.02:
            wz = 0.0

        dyaw = wz * dt
        yaw_mid = self.yaw + 0.5 * dyaw

        self.x += ds * math.cos(yaw_mid)
        self.y += ds * math.sin(yaw_mid)

        self.yaw += dyaw

        vx = ds / dt

        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_footprint"

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz

        self.odom_pub.publish(odom)
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_footprint"

        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0

        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)
        print(
            f"encL={left} encR={right} "
            f"ds={ds:.4f} "
            f"yaw={math.degrees(self.yaw):.2f} "
            f"dyaw={dyaw:.4f}"
        )

    def destroy_node(self):
        try:
            self.bus.shutdown()
        except Exception:
            pass    
        try:
            self.imu_log.close()
        except:
            pass

        super().destroy_node()


def main():
    rclpy.init()
    node = EncoderOdomNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()