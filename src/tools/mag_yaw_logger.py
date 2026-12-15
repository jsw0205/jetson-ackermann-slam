import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import MagneticField

LOG_PATH = "/root/ros2_ws/mag_yaw.txt"

class MagYawLogger(Node):
    def __init__(self):
        super().__init__("mag_yaw_logger")
        self.f = open(LOG_PATH, "w")
        self.sub = self.create_subscription(
            MagneticField,
            "/handsfree/mag",
            self.cb,
            10
        )

    def cb(self, msg):
        x = msg.magnetic_field.x
        y = msg.magnetic_field.y

        yaw_rad = math.atan2(y, x)
        yaw_deg = math.degrees(yaw_rad)

        line = f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}, {x:.6f}, {y:.6f}, {yaw_deg:.3f}\n"
        self.f.write(line)
        self.f.flush()
        print(line, end="")

    def destroy_node(self):
        self.f.close()
        super().destroy_node()

def main():
    rclpy.init()
    node = MagYawLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()