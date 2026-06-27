#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge
import pygame
import cv2
import numpy as np
import math


class Dashboard(Node):
    def __init__(self):
        super().__init__('dashboard')

        self.bridge = CvBridge()

        # Subscribers
        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Float32MultiArray, '/object_info', self.object_callback, 10)

        # Data storage
        self.frame = None
        self.scan = None
        self.object = None

        # Pygame
        pygame.init()
        self.screen = pygame.display.set_mode((1000, 600))
        pygame.display.set_caption("Robot Dashboard")

    def image_callback(self, msg):
        self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def scan_callback(self, msg):
        self.scan = msg

    def object_callback(self, msg):
        self.object = msg.data

    def draw(self):
        self.screen.fill((0, 0, 0))

        # 🔵 CAMERA FEED
        if self.frame is not None:
            frame = cv2.resize(self.frame, (480, 360))
            frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            surf = pygame.surfarray.make_surface(frame.swapaxes(0, 1))
            self.screen.blit(surf, (0, 0))

        # 🔴 LIDAR RADAR
        if self.scan is not None:
            center = (750, 300)

            for i, r in enumerate(self.scan.ranges):
                if math.isinf(r) or math.isnan(r):
                    continue

                angle = self.scan.angle_min + i * self.scan.angle_increment

                x = int(center[0] + r * 80 * math.cos(angle))
                y = int(center[1] + r * 80 * math.sin(angle))

                pygame.draw.circle(self.screen, (0, 255, 0), (x, y), 2)

            pygame.draw.circle(self.screen, (255, 0, 0), center, 5)

        # 🟡 OBJECT INFO TEXT
        font = pygame.font.Font(None, 30)

        if self.object is not None:
            text = f"Center X: {self.object[0]:.1f}  Area: {self.object[1]:.1f}"
        else:
            text = "No object"

        txt_surface = font.render(text, True, (255, 255, 255))
        self.screen.blit(txt_surface, (20, 400))

        pygame.display.flip()


def main():
    rclpy.init()
    node = Dashboard()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            node.draw()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()
    pygame.quit()
