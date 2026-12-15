#!/usr/bin/env python3
import math
import struct

import can
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


CAN_IF = "can0"
CAN_ID = 0x200

MIN_RPM = 1
MAX_RPM = 80
MAX_STEER_DEG = 25

WHEEL_BASE = 0.167
MPS_TO_RPM = 300.0

STOP_V_TH = 0.03   # 이 값보다 작으면 정지 처리


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class CmdVelToCan(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_can")

        self.bus = can.interface.Bus(channel=CAN_IF, interface="socketcan")

        self.sub = self.create_subscription(
            Twist,
            "/cmd_vel",
            self.cmd_cb,
            10
        )

        self.get_logger().info("cmd_vel_to_can started: /cmd_vel -> CAN 0x200")

    def cmd_cb(self, msg):
        v_raw = msg.linear.x
        wz = msg.angular.z

        # 후진 금지
        v = max(0.0, v_raw)

        # 제자리 회전 명령도 저속 전진 회전으로 처리
        if v < 0.02 and abs(wz) > 0.05:
            v = 0.08

        # rpm은 무조건 최소 전진
        rpm = 35

        # 조향 계산
        denom = v if v > 0.02 else 0.08
        steer_rad = math.atan(WHEEL_BASE * wz / denom)
        steer_deg = int(math.degrees(steer_rad))
        steer = -int(clamp(steer_deg, -MAX_STEER_DEG, MAX_STEER_DEG))

        enable = 1

        data = struct.pack("<hhBxxx", rpm, steer, enable)

        can_msg = can.Message(
            arbitration_id=CAN_ID,
            data=data,
            is_extended_id=False
        )

        try:
            self.bus.send(can_msg)
            self.get_logger().info(
                f"v_raw={v_raw:.3f}, v={v:.3f}, wz={wz:.3f} -> rpm={rpm}, steer={steer}, en={enable}"
            )
        except can.CanError as e:
            self.get_logger().error(f"CAN send failed: {e}")

        


def main():
    rclpy.init()
    node = CmdVelToCan()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()