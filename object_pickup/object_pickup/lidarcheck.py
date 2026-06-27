import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np
import cv2
import math


class LidarNavigator(Node):

    def __init__(self):
        super().__init__('lidar_navigator')

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.get_logger().info("🚀 LiDAR Navigator (Top View Fixed) Running")

    def scan_callback(self, msg):

        ranges = np.array(msg.ranges)

        # Clean invalid values
        ranges[np.isinf(ranges)] = msg.range_max
        ranges[np.isnan(ranges)] = msg.range_max

        # ===== SPLIT REGIONS =====
        front = np.concatenate((ranges[:25], ranges[-25:]))
        left = ranges[60:120]
        right = ranges[240:300]

        front_dist = np.min(front)
        left_dist = np.min(left)
        right_dist = np.min(right)

        twist = Twist()

        # ===== NAVIGATION =====
        if front_dist < 0.5:
            twist.linear.x = 0.0

            # Turn toward open space
            if left_dist > right_dist:
                twist.angular.z = 0.6
            else:
                twist.angular.z = -0.6

        else:
            twist.linear.x = 0.2

            # Gentle steering
            if left_dist < 0.4:
                twist.angular.z = -0.3
            elif right_dist < 0.4:
                twist.angular.z = 0.3
            else:
                twist.angular.z = 0.0

        # Clamp angular velocity
        twist.angular.z = max(min(twist.angular.z, 0.8), -0.8)

        self.pub.publish(twist)

        # Draw LiDAR
        self.draw_lidar(msg)

    def draw_lidar(self, msg):

        img_size = 500
        center = img_size // 2
        scale = 120  # pixels per meter

        img = np.zeros((img_size, img_size, 3), dtype=np.uint8)

        for i, r in enumerate(msg.ranges):

            if np.isinf(r) or np.isnan(r):
                continue

            angle = msg.angle_min + i * msg.angle_increment

            # ✅ FIXED TOP-DOWN VIEW (forward = UP)
            x = int(center + r * scale * math.sin(angle))
            y = int(center + r * scale * math.cos(angle))  # <-- corrected

            if 0 <= x < img_size and 0 <= y < img_size:
                img[y, x] = (0, 255, 0)

        # Robot center
        cv2.circle(img, (center, center), 5, (0, 0, 255), -1)

        # Forward direction (UP)
        cv2.line(img, (center, center), (center, center + 100), (255, 0, 0), 2)

        cv2.imshow("LiDAR Top View (Corrected)", img)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = LidarNavigator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
