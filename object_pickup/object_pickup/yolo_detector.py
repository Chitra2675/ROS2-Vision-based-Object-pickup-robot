#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2


class YOLODetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')

        # 🔥 LOAD MODEL (use your absolute path)
        self.model = YOLO('/home/shyam/ros2_ws/src/object_pickup/object_pickup/best.pt')

        # Publisher
        self.pub = self.create_publisher(Float32MultiArray, '/object_info', 10)

        # Image subscriber (robot camera)
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image,
            '/camera/image_raw',   # ⚠️ change if your topic is different
            self.image_callback,
            10
        )

        self.get_logger().info("YOLO Detector Node Started")

    def image_callback(self, msg):
        # Convert ROS image → OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 🔥 YOLO inference (tuned)
        results = self.model(frame, imgsz=416, conf=0.4, verbose=False)

        out_msg = Float32MultiArray()
        detected = False

        for r in results:
            for box in r.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0])

                center_x = (x1 + x2) / 2
                area = (x2 - x1) * (y2 - y1)

                out_msg.data = [float(center_x), float(area)]
                detected = True

                # Draw bounding box
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                break
            break

        # If no detection
        if not detected:
            out_msg.data = [0.0, 0.0]

        # Publish to follower
        self.pub.publish(out_msg)

        # Show debug window
        cv2.imshow("YOLO Detection", frame)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = YOLODetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
