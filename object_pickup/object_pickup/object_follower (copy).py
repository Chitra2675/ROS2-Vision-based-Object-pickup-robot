#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32MultiArray


class ObjectFollower(Node):
    def __init__(self):
        super().__init__('object_follower')

        self.sub = self.create_subscription(
            Float32MultiArray,
            '/object_info',
            self.callback,
            10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.image_center = 320
        self.target_area = 60000

        self.last_seen_time = self.get_clock().now()

    def callback(self, msg):
        now = self.get_clock().now()

        center_x = msg.data[0]
        area = msg.data[1]

        twist = Twist()

        # 🔥 DETECTION MEMORY FIX
        if center_x != 0.0:
            self.last_seen_time = now

        time_since_seen = (now - self.last_seen_time).nanoseconds / 1e9
        detected = time_since_seen < 0.5   # keep detection alive for 0.5 sec

        # =========================
        # SEARCH ONLY IF REALLY LOST
        # =========================
        if not detected:
            self.get_logger().info("SEARCHING (lost object)")
            twist.angular.z = 0.3
            self.cmd_pub.publish(twist)
            return

        # =========================
        # USE LAST VALID DETECTION
        # =========================
        if center_x == 0.0:
            # reuse previous position (do nothing)
            return

        # =========================
        # CONTROL
        # =========================
        error = center_x - self.image_center

        self.get_logger().info(f"TRACKING | error: {error:.1f} | area: {area:.1f}")

        # TURN
        if abs(error) > 50:
            twist.angular.z = -0.3 if error > 0 else 0.3
            twist.linear.x = 0.0
        else:
            twist.angular.z = 0.0
            twist.linear.x = 0.08

        # STOP
        if area > self.target_area:
            self.get_logger().info("STOPPED")
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_pub.publish(twist)


def main():
    rclpy.init()
    node = ObjectFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
