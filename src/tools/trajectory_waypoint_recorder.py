#!/usr/bin/env python3
import os
import csv
import math
import rclpy
from rclpy.node import Node
import tf2_ros

from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray

CSV_PATH = "/root/ros2_ws/waypoints.csv"
SAVE_DIST = 0.30


def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)


class TrajectoryRecorder(Node):
    def __init__(self):
        super().__init__("trajectory_waypoint_recorder")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.points = []
        self.last_x = None
        self.last_y = None

        self.path_pub = self.create_publisher(Path, "/waypoint_path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/waypoint_markers", 10)

        with open(CSV_PATH, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["x", "y", "direction"])

        self.timer = self.create_timer(0.1, self.loop)
        self.vis_timer = self.create_timer(1.0, self.publish_visuals)

        self.get_logger().info(f"recording trajectory to {CSV_PATH}")

    def get_pose(self):
        tf = self.tf_buffer.lookup_transform(
            "map",
            "base_footprint",
            rclpy.time.Time()
        )

        x = tf.transform.translation.x
        y = tf.transform.translation.y
        return x, y

    def save_point(self, x, y):
        self.points.append((x, y))

        with open(CSV_PATH, "a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([x, y, "forward"])

        self.get_logger().info(
            f"saved #{len(self.points)-1}: x={x:.3f}, y={y:.3f}"
        )

    def loop(self):
        try:
            x, y = self.get_pose()
        except Exception:
            return

        if self.last_x is None:
            self.last_x = x
            self.last_y = y
            self.save_point(x, y)
            return

        d = dist(self.last_x, self.last_y, x, y)

        if d >= SAVE_DIST:
            self.last_x = x
            self.last_y = y
            self.save_point(x, y)

    def publish_visuals(self):
        now = self.get_clock().now().to_msg()

        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = now

        markers = MarkerArray()

        line = Marker()
        line.header.frame_id = "map"
        line.header.stamp = now
        line.ns = "trajectory"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.04
        line.color.a = 1.0
        line.color.g = 1.0

        for i, (x, y) in enumerate(self.points):
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = now
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)

            line.points.append(pose.pose.position)

            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns = "trajectory_points"
            m.id = i + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = 0.15
            m.scale.y = 0.15
            m.scale.z = 0.15
            m.color.a = 1.0
            m.color.b = 1.0

            markers.markers.append(m)

        markers.markers.append(line)

        self.path_pub.publish(path)
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = TrajectoryRecorder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()