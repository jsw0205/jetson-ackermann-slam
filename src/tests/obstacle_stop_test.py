#!/usr/bin/env python3
import math
import time
import struct
import can

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import tf2_ros


CAN_IF = "can0"
CAN_ID = 0x200
ENABLE = 1

DRIVE_RPM = 35
AVOID_RPM = 35
STOP_RPM = 0

OBSTACLE_DIST = 1.00
MAX_VALID_DIST = 2.0
FREE_DIST = 1.00

FRONT_DEG = 30.0

SPACE_MIN_DEG = 15.0
SPACE_MAX_DEG = 85.0

OBJECT_SIDE_MIN_DEG = 45.0
OBJECT_SIDE_MAX_DEG = 120.0

OBJECT_BACK_MIN_DEG = 100.0
OBJECT_BACK_MAX_DEG = 170.0

SIDE_DETECT_DIST = 1.20
BACK_DETECT_DIST = 1.20

AVOID_STEER_DEG = 45
RECOVER_STEER_DEG = 20

STOP_TIME = 0.5
PASS_EXTRA_TIME = 1.8

YAW_DONE_DEG = 5.0
MAX_AVOID_TIME = 10.0
MAX_RECOVER_TIME = 4.0

SMALL_BLOCK_GAP = 3

FREE_COUNT_WEIGHT = 1.0
MAX_GAP_WEIGHT = 2.0
AVG_DIST_WEIGHT = 5.0


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def max_free_gap(free_list):
    best = 0
    cur = 0
    blocked = 0

    for is_free in free_list:
        if is_free:
            cur += 1 + blocked
            blocked = 0
        else:
            blocked += 1
            if blocked > SMALL_BLOCK_GAP:
                best = max(best, cur)
                cur = 0
                blocked = 0

    best = max(best, cur)
    return best


class ObstacleAvoidTest(Node):
    def __init__(self):
        super().__init__("obstacle_avoid_test")

        self.bus = can.interface.Bus(
            channel=CAN_IF,
            interface="socketcan"
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )

        self.mode = "NORMAL"
        self.mode_start_time = time.time()

        self.front_min = float("inf")

        self.left_avg = 0.0
        self.right_avg = 0.0
        self.left_free = 0
        self.right_free = 0
        self.left_gap = 0
        self.right_gap = 0
        self.left_score = 0.0
        self.right_score = 0.0

        self.left_side_min = float("inf")
        self.right_side_min = float("inf")

        self.left_back_min = float("inf")
        self.right_back_min = float("inf")

        self.avoid_dir = None
        self.start_yaw = None
        self.normal_yaw = 0.0

        self.side_seen = False
        self.back_seen_time = None

        self.last_cmd = None

        self.scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.loop
        )

        self.get_logger().info("obstacle avoid test started")

    def send_can(self, rpm, steer, enable=ENABLE):
        data = struct.pack(
            "<hhBxxx",
            int(rpm),
            int(steer),
            int(enable)
        )

        msg = can.Message(
            arbitration_id=CAN_ID,
            data=data,
            is_extended_id=False
        )

        try:
            self.bus.send(msg)
        except can.CanError as e:
            self.get_logger().error(f"CAN send failed: {e}")

    def set_mode(self, mode):
        if self.mode != mode:
            self.mode = mode
            self.mode_start_time = time.time()
            self.get_logger().warn(f"MODE -> {mode}")

    def get_yaw(self):
        tf = self.tf_buffer.lookup_transform(
            "odom",
            "base_footprint",
            rclpy.time.Time()
        )

        return yaw_from_quat(tf.transform.rotation)

    def update_normal_yaw(self):
        try:
            self.normal_yaw = self.get_yaw()
        except Exception as e:
            self.get_logger().warn(f"normal yaw get failed: {e}")

    def scan_callback(self, msg):
        front_angle = math.radians(FRONT_DEG)

        space_min = math.radians(SPACE_MIN_DEG)
        space_max = math.radians(SPACE_MAX_DEG)

        object_side_min = math.radians(OBJECT_SIDE_MIN_DEG)
        object_side_max = math.radians(OBJECT_SIDE_MAX_DEG)

        object_back_min = math.radians(OBJECT_BACK_MIN_DEG)
        object_back_max = math.radians(OBJECT_BACK_MAX_DEG)

        front_min = float("inf")

        left_sum = 0.0
        left_cnt = 0
        right_sum = 0.0
        right_cnt = 0

        left_free = 0
        right_free = 0

        left_free_list = []
        right_free_list = []

        left_side_min = float("inf")
        right_side_min = float("inf")

        left_back_min = float("inf")
        right_back_min = float("inf")

        for i, raw_r in enumerate(msg.ranges):
            if not math.isfinite(raw_r) or raw_r <= 0.0:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            r = min(raw_r, MAX_VALID_DIST)

            if -front_angle <= angle <= front_angle:
                front_min = min(front_min, raw_r)

            if space_min <= angle <= space_max:
                left_sum += r
                left_cnt += 1

                is_free = raw_r > FREE_DIST
                left_free_list.append(is_free)

                if is_free:
                    left_free += 1

            elif -space_max <= angle <= -space_min:
                right_sum += r
                right_cnt += 1

                is_free = raw_r > FREE_DIST
                right_free_list.append(is_free)

                if is_free:
                    right_free += 1

            if object_side_min <= angle <= object_side_max:
                left_side_min = min(left_side_min, raw_r)

            elif -object_side_max <= angle <= -object_side_min:
                right_side_min = min(right_side_min, raw_r)

            if object_back_min <= angle <= object_back_max:
                left_back_min = min(left_back_min, raw_r)

            elif -object_back_max <= angle <= -object_back_min:
                right_back_min = min(right_back_min, raw_r)

        self.front_min = front_min

        self.left_avg = left_sum / left_cnt if left_cnt > 0 else 0.0
        self.right_avg = right_sum / right_cnt if right_cnt > 0 else 0.0

        self.left_free = left_free
        self.right_free = right_free

        self.left_gap = max_free_gap(left_free_list)
        self.right_gap = max_free_gap(right_free_list)

        self.left_score = (
            FREE_COUNT_WEIGHT * self.left_free +
            MAX_GAP_WEIGHT * self.left_gap +
            AVG_DIST_WEIGHT * self.left_avg
        )

        self.right_score = (
            FREE_COUNT_WEIGHT * self.right_free +
            MAX_GAP_WEIGHT * self.right_gap +
            AVG_DIST_WEIGHT * self.right_avg
        )

        self.left_side_min = left_side_min
        self.right_side_min = right_side_min

        self.left_back_min = left_back_min
        self.right_back_min = right_back_min

    def decide_direction(self):
        if self.left_score > self.right_score:
            self.avoid_dir = "LEFT"
        elif self.right_score > self.left_score:
            self.avoid_dir = "RIGHT"
        else:
            if self.left_avg >= self.right_avg:
                self.avoid_dir = "LEFT"
            else:
                self.avoid_dir = "RIGHT"

        self.side_seen = False
        self.back_seen_time = None

        self.start_yaw = self.normal_yaw

        self.get_logger().warn(
            f"DECIDE dir={self.avoid_dir} "
            f"L_score={self.left_score:.2f} "
            f"R_score={self.right_score:.2f} "
            f"L_free={self.left_free} "
            f"R_free={self.right_free} "
            f"L_gap={self.left_gap} "
            f"R_gap={self.right_gap} "
            f"L_avg={self.left_avg:.2f} "
            f"R_avg={self.right_avg:.2f} "
            f"start_yaw={math.degrees(self.start_yaw):.1f}"
        )

    def obstacle_on_side(self):
        if self.avoid_dir == "LEFT":
            return self.right_side_min < SIDE_DETECT_DIST

        if self.avoid_dir == "RIGHT":
            return self.left_side_min < SIDE_DETECT_DIST

        return False

    def obstacle_behind_side(self):
        if self.avoid_dir == "LEFT":
            return self.right_back_min < BACK_DETECT_DIST

        if self.avoid_dir == "RIGHT":
            return self.left_back_min < BACK_DETECT_DIST

        return False

    def avoid_steer(self):
        if self.avoid_dir == "LEFT":
            return -AVOID_STEER_DEG

        if self.avoid_dir == "RIGHT":
            return AVOID_STEER_DEG

        return 0

    def recover_steer(self):
        if self.avoid_dir == "LEFT":
            return -RECOVER_STEER_DEG

        if self.avoid_dir == "RIGHT":
            return RECOVER_STEER_DEG

        return 0

    def loop(self):
        now = time.time()
        elapsed = now - self.mode_start_time

        rpm = STOP_RPM
        steer = 0

        if self.mode == "NORMAL":
            self.avoid_dir = None
            self.start_yaw = None
            self.side_seen = False
            self.back_seen_time = None

            if self.front_min < OBSTACLE_DIST:
                self.set_mode("STOP_AND_DECIDE")
                rpm = STOP_RPM
                steer = 0
            else:
                self.update_normal_yaw()
                rpm = DRIVE_RPM
                steer = 0

        elif self.mode == "STOP_AND_DECIDE":
            rpm = STOP_RPM
            steer = 0

            if elapsed >= STOP_TIME:
                self.decide_direction()
                self.set_mode("AVOID_AROUND")

        elif self.mode == "AVOID_AROUND":
            rpm = AVOID_RPM
            steer = self.avoid_steer()

            if self.obstacle_on_side():
                if not self.side_seen:
                    self.get_logger().info("obstacle is on side")
                self.side_seen = True

            if self.side_seen and self.obstacle_behind_side():
                side_clear = not self.obstacle_on_side()
                back_seen = self.obstacle_behind_side()

                if self.side_seen and side_clear and back_seen:
                    if self.back_seen_time is None:
                        self.back_seen_time = now
                        self.get_logger().info("obstacle passed and side clear")

                    if now - self.back_seen_time >= PASS_EXTRA_TIME:
                        self.get_logger().warn("AVOID COMPLETE -> RECOVER_HEADING")
                        self.set_mode("RECOVER_HEADING")
                else:
                    self.back_seen_time = None

            if elapsed >= MAX_AVOID_TIME:
                self.get_logger().warn("AVOID TIMEOUT -> RECOVER_HEADING")
                self.set_mode("RECOVER_HEADING")

        elif self.mode == "RECOVER_HEADING":
            rpm = AVOID_RPM

            try:
                yaw = self.get_yaw()
                yaw_error = normalize_angle(self.start_yaw - yaw)
            except Exception as e:
                self.get_logger().warn(f"yaw recover failed: {e}")
                yaw = 0.0
                yaw_error = 0.0

            if abs(math.degrees(yaw_error)) <= YAW_DONE_DEG:
                self.get_logger().warn(
                    f"RECOVER DONE "
                    f"start_yaw={math.degrees(self.start_yaw):.1f} "
                    f"current_yaw={math.degrees(yaw):.1f} "
                    f"yaw_error={math.degrees(yaw_error):.1f}"
                )
                self.set_mode("NORMAL")
                rpm = DRIVE_RPM
                steer = 0
            else:
                steer = self.recover_steer()

            if elapsed >= MAX_RECOVER_TIME:
                self.get_logger().warn(
                    f"RECOVER TIMEOUT -> NORMAL "
                    f"yaw_error={math.degrees(yaw_error):.1f}"
                )
                self.set_mode("NORMAL")
                rpm = DRIVE_RPM
                steer = 0

        else:
            self.set_mode("NORMAL")
            rpm = STOP_RPM
            steer = 0

        self.send_can(rpm, steer, ENABLE)

        cmd = (rpm, steer, self.mode)

        if cmd != self.last_cmd:
            self.get_logger().info(
                f"cmd mode={self.mode} rpm={rpm} steer={steer} "
                f"front={self.front_min:.2f}"
            )
            self.last_cmd = cmd

    def destroy_node(self):
        try:
            self.send_can(0, 0, 1)
            self.bus.shutdown()
        except Exception:
            pass

        super().destroy_node()


def main():
    rclpy.init()
    node = ObstacleAvoidTest()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()