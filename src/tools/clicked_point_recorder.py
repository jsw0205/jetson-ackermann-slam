#!/usr/bin/env python3
import os
import csv
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

CSV_PATH = "/root/ros2_ws/waypoints.csv"


class ClickedPointRecorder(Node):
    def __init__(self):
        super().__init__("clicked_point_recorder")

        self.points = []

        self.sub = self.create_subscription(
            PointStamped,
            "/clicked_point",
            self.cb,
            10
        )

        self.path_pub = self.create_publisher(Path, "/waypoint_path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/waypoint_markers", 10)

        if not os.path.exists(CSV_PATH):
            with open(CSV_PATH, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["x", "y", "direction"])
        else:
            self.load_existing_points()

        self.create_timer(1.0, self.publish_visuals)

        self.get_logger().info(f"recording clicked points to {CSV_PATH}")
        self.get_logger().info(f"loaded existing points: {len(self.points)}")

    def load_existing_points(self):
        with open(CSV_PATH, "r") as f:
            reader = csv.DictReader(f)
            for row in reader:
                self.points.append({
                    "x": float(row["x"]),
                    "y": float(row["y"]),
                    "direction": row.get("direction", "forward").strip()
                })

    def cb(self, msg):
        x = msg.point.x
        y = msg.point.y

        self.points.append({
            "x": x,
            "y": y,
            "direction": "forward"
        })

        with open(CSV_PATH, "a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([x, y, "forward"])

        self.publish_visuals()

        self.get_logger().info(
            f"saved point #{len(self.points)-1}: x={x:.3f}, y={y:.3f}, direction=forward"
        )

    def publish_visuals(self):
        now = self.get_clock().now().to_msg()

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = now

        markers = MarkerArray()

        line = Marker()
        line.header.frame_id = "map"
        line.header.stamp = now
        line.ns = "clicked_waypoint_line"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.05
        line.color.a = 1.0
        line.color.g = 1.0

        for i, p in enumerate(self.points):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = now
            pose.pose.position.x = p["x"]
            pose.pose.position.y = p["y"]
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

            line.points.append(pose.pose.position)

            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns = "clicked_waypoint_points"
            m.id = i + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = p["x"]
            m.pose.position.y = p["y"]
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = 0.18
            m.scale.y = 0.18
            m.scale.z = 0.18
            m.color.a = 1.0
            m.color.b = 1.0

            markers.markers.append(m)

        markers.markers.append(line)

        self.path_pub.publish(path)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = ClickedPointRecorder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()