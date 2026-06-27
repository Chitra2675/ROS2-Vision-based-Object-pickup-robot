#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np

class YellowDetector(Node):
    def __init__(self):
        super().__init__('yellow_detector')

        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.callback,
            10)

        self.pub = self.create_publisher(
            Float32MultiArray,
            '/object_info',
            10)

    def callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Yellow range
        lower = np.array([20, 100, 100])
        upper = np.array([35, 255, 255])

        mask = cv2.inRange(hsv, lower, upper)

        # Clean noise
        mask = cv2.GaussianBlur(mask, (5, 5), 0)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        data = Float32MultiArray()

        if contours:
            c = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(c)

            if area > 1000:
                x, y, w, h = cv2.boundingRect(c)
                center_x = x + w // 2

                data.data = [float(center_x), float(area)]

                # Draw debug
                cv2.rectangle(frame, (x, y), (x+w, y+h), (0,255,0), 2)
                cv2.circle(frame, (center_x, y+h//2), 5, (0,0,255), -1)
            else:
                data.data = [0.0, 0.0]
        else:
            data.data = [0.0, 0.0]

        self.pub.publish(data)

        cv2.imshow("Yellow Detection", frame)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = YellowDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
