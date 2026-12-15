#!/usr/bin/env python3
import math
import struct
from collections import deque

import can
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry


CAN_IF = "can0"
CAN_ID = 0x200

RPM_FWD = 25
RPM_BACK = -25

STEER_LEFT = -45
STEER_ZERO = 0

# trend detector
HIST_LEN = 10
HALF_WIN = 5
TREND_TH = 0.15
HOLD_COUNT = 3

# parking motion
SETUP_YAW_DEG = 20.0
FINAL_YAW_TOL_DEG = 5.0

# lidar sectors
RIGHT_SECTOR = (-100, -60)
REAR_RIGHT_SECTOR = (-170, -110)
REAR_NEAR_DIST = 0.30
REAR_COUNT_TH = 3


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def angle_diff(a, b):
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


class ParkingTest(Node):
    def __init__(self):
        super().__init__("parking_test")

        self.bus = can.interface.Bus(channel=CAN_IF, interface="socketcan")

        self.scan = None
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.state = "WAIT_FALL"
        self.start_yaw = 0.0

        self.right_hist = deque(maxlen=HIST_LEN)
        self.fall_count = 0
        self.rise_count = 0
        self.rear_close_count = 0

        self.create_subscription(LaserScan, "/scan", self.scan_cb, 10)
        self.create_subscription(Odometry, "/wheel/odom", self.odom_cb, 10)

        self.timer = self.create_timer(0.10, self.loop)

    def scan_cb(self, msg):
        self.scan = msg

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)

    def send_can(self, rpm, steer, enable=1):
        rpm = int(clamp(rpm, -100, 100))
        steer = int(clamp(steer, -45, 45))
        enable = int(enable)

        data = struct.pack("<hhBxxx", rpm, steer, enable)

        msg = can.Message(
            arbitration_id=CAN_ID,
            data=data,
            is_extended_id=False
        )

        try:
            self.bus.send(msg, timeout=0.01)
        except can.CanError as e:
            self.get_logger().warn(f"CAN send failed: {e}")

    def stop(self):
        self.send_can(0, 0, 1)

    def sector_values(self, deg_min, deg_max):
        if self.scan is None:
            return []

        vals = []
        for i, r in enumerate(self.scan.ranges):
            if not math.isfinite(r) or r <= 0.05:
                continue

            deg = math.degrees(self.scan.angle_min + i * self.scan.angle_increment)
            if deg_min <= deg <= deg_max:
                vals.append(r)

        return vals

    def sector_min(self, deg_min, deg_max):
        vals = self.sector_values(deg_min, deg_max)
        if not vals:
            return float("inf")
        return min(vals)

    def sector_near_count(self, deg_min, deg_max, max_dist):
        vals = self.sector_values(deg_min, deg_max)
        return sum(1 for v in vals if v < max_dist)

    def right_trend(self):
        if len(self.right_hist) < HIST_LEN:
            return 0.0

        old_vals = list(self.right_hist)[:HALF_WIN]
        new_vals = list(self.right_hist)[HALF_WIN:]

        old_avg = sum(old_vals) / len(old_vals)
        new_avg = sum(new_vals) / len(new_vals)

        return new_avg - old_avg

    def rear_right_close(self):
        a, b = REAR_RIGHT_SECTOR
        return self.sector_near_count(a, b, REAR_NEAR_DIST) >= REAR_COUNT_TH

    def loop(self):
        r_a, r_b = RIGHT_SECTOR
        rr_a, rr_b = REAR_RIGHT_SECTOR

        right_dist = self.sector_min(r_a, r_b)
        rear_right_min = self.sector_min(rr_a, rr_b)
        rear_right_count = self.sector_near_count(rr_a, rr_b, REAR_NEAR_DIST)

        if math.isfinite(right_dist):
            self.right_hist.append(right_dist)

        trend = self.right_trend()

        self.get_logger().info(
            f"state={self.state} right={right_dist:.2f} trend={trend:.2f} "
            f"fall_cnt={self.fall_count} rise_cnt={self.rise_count} "
            f"rear={rear_right_min:.2f} rear_cnt={rear_right_count}"
        )

        if self.state == "WAIT_FALL":
            self.send_can(RPM_FWD, STEER_ZERO)

            if trend < -TREND_TH:
                self.fall_count += 1
            else:
                self.fall_count = 0

            if self.fall_count >= HOLD_COUNT:
                self.get_logger().info("FALL detected -> WAIT_RISE")
                self.state = "WAIT_RISE"
                self.fall_count = 0
                self.rise_count = 0
                self.right_hist.clear()

        elif self.state == "WAIT_RISE":
            self.send_can(RPM_FWD, STEER_ZERO)

            if trend > TREND_TH:
                self.rise_count += 1
            else:
                self.rise_count = 0

            if self.rise_count >= HOLD_COUNT:
                self.get_logger().info("RISE detected -> WAIT_SECOND_FALL")
                self.state = "WAIT_SECOND_FALL"
                self.rise_count = 0
                self.fall_count = 0
                self.right_hist.clear()

        elif self.state == "WAIT_SECOND_FALL":
            self.send_can(RPM_FWD, STEER_ZERO)

            if self.rear_right_close():
                self.rear_close_count += 1
            else:
                self.rear_close_count = 0

            self.get_logger().info(
                f"WAIT_SECOND_FALL rear_close_count={self.rear_close_count}"
            )

            if self.rear_close_count >= HOLD_COUNT:
                self.get_logger().info("REAR WALL detected -> SETUP_LEFT")
                self.start_yaw = self.yaw
                self.state = "SETUP_LEFT"
                self.rear_close_count = 0

        elif self.state == "SETUP_LEFT":
            self.send_can(RPM_FWD, STEER_LEFT)

            yaw_err = math.degrees(angle_diff(self.yaw, self.start_yaw))
            self.get_logger().info(f"SETUP_LEFT yaw_err={yaw_err:.1f}")

            if abs(yaw_err) >= SETUP_YAW_DEG:
                self.get_logger().info("SETUP done -> BACK_STRAIGHT")
                self.state = "BACK_STRAIGHT"
                self.rear_close_count = 0

        elif self.state == "BACK_STRAIGHT":
            self.send_can(RPM_BACK, STEER_ZERO)

            if self.rear_right_close():
                self.rear_close_count += 1
            else:
                self.rear_close_count = 0

            self.get_logger().info(
                f"BACK_STRAIGHT rear_close_count={self.rear_close_count}"
            )

            if self.rear_close_count >= HOLD_COUNT:
                self.get_logger().info("REAR RIGHT CLOSE -> BACK_LEFT")
                self.state = "BACK_LEFT"

        elif self.state == "BACK_LEFT":
            self.send_can(RPM_BACK, STEER_LEFT)

            yaw_err = math.degrees(angle_diff(self.yaw, self.start_yaw))
            self.get_logger().info(f"BACK_LEFT yaw_err={yaw_err:.1f}")

            if abs(yaw_err) <= FINAL_YAW_TOL_DEG:
                self.get_logger().info("PARK DONE")
                self.state = "DONE"
                self.stop()

        elif self.state == "DONE":
            self.stop()
            self.get_logger().info("DONE stop")


def main():
    rclpy.init()
    node = ParkingTest()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()