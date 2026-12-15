import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys


class TrafficLightNode(Node):

    def __init__(self):
        super().__init__('traffic_light_node')

        self.publisher = self.create_publisher(
            String,
            '/traffic_state',
            10
        )
        self.enable_sub = self.create_subscription(
            String,
            '/traffic_enable',
            self.enable_callback,
            10
        )

        self.shutdown_requested = False
        self.cap = cv2.VideoCapture(0)

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1024)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 768)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))

        self.no_red_count = 0
        self.GO_CONFIRM_COUNT = 5

        if not self.cap.isOpened():
            self.get_logger().error("Camera Open Failed")
            return

        self.last_state = ""

        self.timer = self.create_timer(
            0.3,
            self.process_frame
        )
    def enable_callback(self, msg):
        if msg.data.strip().upper() == "OFF":
            self.get_logger().info("Traffic camera OFF")

            if self.cap.isOpened():
                self.cap.release()

            self.destroy_node()
            rclpy.shutdown()
            sys.exit(0)
    
    def process_frame(self):
        if self.shutdown_requested:
            self.cap.release()
            rclpy.shutdown()
            return
        ret, frame = self.cap.read()

        if not ret:
            return

        frame_h, frame_w = frame.shape[:2]

        ROI_Y1 = 0
        ROI_Y2 = frame_h // 2

        ROI_X1 = frame_w // 2
        ROI_X2 = frame_w

        roi = frame[ROI_Y1:ROI_Y2, ROI_X1:ROI_X2]

        SCALE = 2.0

        roi_big = cv2.resize(
            roi,
            None,
            fx=SCALE,
            fy=SCALE,
            interpolation=cv2.INTER_LINEAR
        )

        hsv = cv2.cvtColor(
            roi_big,
            cv2.COLOR_BGR2HSV
        )

        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])

        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([179, 255, 255])

        mask_red1 = cv2.inRange(
            hsv,
            lower_red1,
            upper_red1
        )

        mask_red2 = cv2.inRange(
            hsv,
            lower_red2,
            upper_red2
        )

        red_mask = cv2.bitwise_or(
            mask_red1,
            mask_red2
        )

        red_mask = cv2.morphologyEx(
            red_mask,
            cv2.MORPH_OPEN,
            np.ones((3, 3), np.uint8)
        )

        red_detected = False

        circles = cv2.HoughCircles(
            red_mask,
            cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=20,
            param1=50,
            param2=8,
            minRadius=2,
            maxRadius=15
        )

        if circles is not None:
            circles = np.round(
                circles[0, :]
            ).astype("int")

            for x, y, r in circles:
                if 2 <= r <= 15:
                    red_detected = True
                    break

        if red_detected:
            state = "STOP"
            self.no_red_count = 0
        else:
            self.no_red_count += 1

            if self.no_red_count >= self.GO_CONFIRM_COUNT:
                state = "GO"
            else:
                state = self.last_state if self.last_state else "GO"

        if state != self.last_state:
            msg = String()
            msg.data = state

            self.publisher.publish(msg)

            self.get_logger().info(
                f"STATE : {state}"
            )

            self.last_state = state

    def destroy_node(self):
        if self.cap.isOpened():
            self.cap.release()

        super().destroy_node()


def main():
    rclpy.init()

    node = TrafficLightNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()