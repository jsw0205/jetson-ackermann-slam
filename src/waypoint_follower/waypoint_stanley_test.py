#!/usr/bin/env python3
import math
import csv
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
import struct
import can
import time
from std_msgs.msg import String

WAYPOINT_CSV = "/root/ros2_ws/waypoints.csv"

TARGET_RADIUS = 0.35    
STANLEY_K = 1.0
FIXED_SPEED = 1.2
MAX_STEER_DEG = 45
CAN_IF = "can0"
CAN_ID = 0x200
def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)


class StanleyTest(Node):
    def __init__(self):
        super().__init__("waypoint_stanley_test")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.waypoints = self.load_waypoints(WAYPOINT_CSV)
        self.idx = 0
        self.stop_done = False
        self.stop_start_time = None

        self.timer = self.create_timer(0.1, self.loop)
        self.create_timer(1.0, self.publish_visuals)
        self.traffic_state = "GO"
        self.traffic_off_sent = False

        self.traffic_sub = self.create_subscription(
            String,
            "/traffic_state",
            self.traffic_callback,
            10
        )

        self.traffic_enable_pub = self.create_publisher(
            String,
            "/traffic_enable",
            10
        )
        self.get_logger().info(f"loaded waypoints: {len(self.waypoints)}")
        self.path_pub = self.create_publisher(Path, "/waypoint_path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/waypoint_markers", 10)
        self.bus = can.interface.Bus(channel=CAN_IF, interface="socketcan")
        self.log_file = open("/root/ros2_ws/stanley_drive_log.csv", "w", newline="")
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow([
            "time", "idx",
            "x", "y", "yaw_deg",
            "target_x", "target_y",
            "distance_error",
            "steer_deg", "rpm", "can_steer"
        ])
    
    def traffic_callback(self, msg):
        self.traffic_state = msg.data.strip()

    def send_can(self, rpm, steer, enable=1):
        data = struct.pack("<hhBxxx", int(rpm), int(steer), int(enable))

        msg = can.Message(
            arbitration_id=CAN_ID,
            data=data,
            is_extended_id=False
        )

        try:
            self.bus.send(msg)
        except can.CanError as e:
            self.get_logger().error(f"CAN send failed: {e}")
    def load_waypoints(self, path):
        wps = []
        with open(path, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                wps.append({
                    "x": float(row["x"]),
                    "y": float(row["y"]),
                    "direction": row.get("direction", "forward").strip()
                })
        return wps

    def get_pose(self):
        tf = self.tf_buffer.lookup_transform(
            "map",
            "base_footprint",
            rclpy.time.Time()
        )

        x = tf.transform.translation.x
        y = tf.transform.translation.y
        yaw = yaw_from_quat(tf.transform.rotation)
        return x, y, yaw

    def stanley(self, x, y, yaw):
        if self.idx >= len(self.waypoints):
            return 0.0

        wp = self.waypoints[self.idx]

        if self.idx == 0:
            next_wp = self.waypoints[1]
            path_yaw = math.atan2(
                next_wp["y"] - wp["y"],
                next_wp["x"] - wp["x"]
            )
        else:
            prev_wp = self.waypoints[self.idx - 1]
            path_yaw = math.atan2(
                wp["y"] - prev_wp["y"],
                wp["x"] - prev_wp["x"]
            )
        heading_error = normalize_angle(path_yaw - yaw)

        dx = x - wp["x"]
        dy = y - wp["y"]
        cross_track_error = dx * math.sin(path_yaw) - dy * math.cos(path_yaw)

        steer = heading_error + math.atan2(
            STANLEY_K * cross_track_error,
            FIXED_SPEED + 1e-3
        )

        steer_deg = math.degrees(steer)
        steer_deg = max(-MAX_STEER_DEG, min(MAX_STEER_DEG, steer_deg))
        return steer_deg
    def publish_visuals(self):
        now = self.get_clock().now().to_msg()

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = now

        markers = MarkerArray()

        line = Marker()
        line.header.frame_id = "map"
        line.header.stamp = now
        line.ns = "waypoints"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.04
        line.color.a = 1.0
        line.color.g = 1.0

        for i, wp in enumerate(self.waypoints):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = now
            pose.pose.position.x = wp["x"]
            pose.pose.position.y = wp["y"]
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

            line.points.append(pose.pose.position)

            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns = "waypoint_points"
            m.id = i + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = wp["x"]
            m.pose.position.y = wp["y"]
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = 0.15
            m.scale.y = 0.15
            m.scale.z = 0.15
            m.color.a = 1.0

            if i == self.idx:
                m.color.r = 1.0
            else:
                m.color.b = 1.0

            markers.markers.append(m)

        markers.markers.append(line)

        self.path_pub.publish(path)
        self.marker_pub.publish(markers)

    def loop(self):
        if self.idx >= len(self.waypoints):
            self.get_logger().info("finished all waypoints")
            return

        try:
            x, y, yaw = self.get_pose()
        except Exception as e:
            self.get_logger().warn(f"TF lookup failed: {e}")
            return

        wp = self.waypoints[self.idx]
        d = dist(x, y, wp["x"], wp["y"])
        if self.idx >= 82 and not self.traffic_off_sent:
            msg = String()
            msg.data = "OFF"
            self.traffic_enable_pub.publish(msg)
            self.traffic_off_sent = True
            self.get_logger().info("traffic camera off sent")
        if 79 <= self.idx <= 81 and self.traffic_state == "STOP":
            self.send_can(0, 0, 1)
            self.get_logger().info(
                f"TRAFFIC STOP idx={self.idx} state={self.traffic_state}"
            )
            return    
        if d < TARGET_RADIUS:
            self.idx += 1
            self.get_logger().info(f"waypoint reached -> idx {self.idx}")
            return
        if 231 <= self.idx <= 233 and not self.stop_done:
            if self.stop_start_time is None:
                self.stop_start_time = time.time()
                self.get_logger().info(f"STOP START idx={self.idx}")

            if time.time() - self.stop_start_time < 3.0:
                self.send_can(0, 0, 1)
                return

            self.stop_done = True
            self.stop_start_time = None
            self.get_logger().info("STOP DONE")
        steer_deg = self.stanley(x, y, yaw)

        direction = wp["direction"]
        rpm = 60 if direction == "forward" else -20
        can_steer = -int(steer_deg) 
        now = self.get_clock().now().nanoseconds * 1e-9
        self.log_writer.writerow([
            now,
            self.idx,
            x,
            y,
            math.degrees(yaw),
            wp["x"],
            wp["y"],
            d,
            steer_deg,
            rpm,
            can_steer
        ])
        self.log_file.flush()
        self.send_can(rpm, can_steer, 1)
        self.get_logger().info(
            f"idx={self.idx} "
            f"pose=({x:.2f},{y:.2f},{math.degrees(yaw):.1f}) "
            f"target=({wp['x']:.2f},{wp['y']:.2f}) "
            f"d={d:.2f} "
            f"dir={direction} "
            f"rpm={rpm} "
            f"steer={steer_deg:.1f}"
        )

def destroy_node(self):
    try:
        self.log_file.close()
    except Exception:
        pass

    try:
        self.bus.shutdown()
    except Exception:
        pass

    super().destroy_node()
def main():
    rclpy.init()
    node = StanleyTest()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()