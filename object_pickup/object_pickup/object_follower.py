import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import time


class ObjectFollower(Node):

    def __init__(self):
        super().__init__('object_follower')

        self.bridge = CvBridge()
        self.model = YOLO('/home/shyam/ros2_ws/src/object_pickup/object_pickup/best.pt')

        self.image_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.gripper_pub = self.create_publisher(String, '/gripper_cmd', 10)

        # ===== PARAMETERS =====
        self.DEAD_ZONE = 15
        self.NEAR_AREA = 11000

        # 🎯 GRIP ZONE
        self.GRIP_X_RATIO = 0.5
        self.GRIP_Y_RATIO = 0.75
        self.GRIP_TOL_X = 40
        self.GRIP_TOL_Y = 40

        # ===== PID =====
        self.kp = 0.0025
        self.kd = 0.001
        self.prev_error = 0

        # MEMORY
        self.last_error = 0
        self.last_area = 0
        self.last_seen_counter = 0

        self.state = "SEARCH"

        self.get_logger().info("🚀 OBJECT FOLLOWER WITH PID + GRIP ZONE")

    # ===== GRIPPER =====
    def send_gripper(self, cmd):
        msg = String()
        msg.data = cmd
        self.gripper_pub.publish(msg)

    # ===== MAIN =====
    def image_callback(self, msg):

        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w, _ = frame.shape
        twist = Twist()

        # ===== YOLO =====
        results = self.model(frame, imgsz=320, verbose=False)

        detected = False

        if len(results[0].boxes) > 0:
            detected = True

            best_box = max(
                results[0].boxes,
                key=lambda b: (b.xyxy[0][2]-b.xyxy[0][0]) *
                              (b.xyxy[0][3]-b.xyxy[0][1])
            )

            x1, y1, x2, y2 = map(int, best_box.xyxy[0])

            cx = int((x1 + x2)/2)
            cy = int((y1 + y2)/2)

            area = (x2-x1)*(y2-y1)

            # 🎯 GRIP TARGET
            GRIP_X = int(w * self.GRIP_X_RATIO)
            GRIP_Y = int(h * self.GRIP_Y_RATIO)

            error_x = cx - GRIP_X
            error_y = cy - GRIP_Y

            self.last_error = error_x
            self.last_area = area
            self.last_seen_counter = 5

            # Draw detection
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

            # Draw grip zone
            cv2.rectangle(frame,
                          (GRIP_X - self.GRIP_TOL_X, GRIP_Y - self.GRIP_TOL_Y),
                          (GRIP_X + self.GRIP_TOL_X, GRIP_Y + self.GRIP_TOL_Y),
                          (255, 0, 0), 2)

        else:
            if self.last_seen_counter > 0:
                error_x = self.last_error
                error_y = 0
                area = self.last_area
                self.last_seen_counter -= 1
            else:
                # search rotation
                twist.angular.z = 0.3
                self.cmd_pub.publish(twist)
                cv2.imshow("YOLO", frame)
                cv2.waitKey(1)
                return

        # ===== GRIP CHECK =====
        if abs(error_x) < self.GRIP_TOL_X and abs(error_y) < self.GRIP_TOL_Y and area > self.NEAR_AREA:

            self.get_logger().info("🎯 ALIGNED → GRAB")

            self.cmd_pub.publish(Twist())
            time.sleep(0.5)

            self.send_gripper("HALF")
            time.sleep(0.5)

            t = Twist()
            t.linear.x = 0.03
            self.cmd_pub.publish(t)
            time.sleep(0.8)

            self.cmd_pub.publish(Twist())

            self.send_gripper("CLOSE")
            time.sleep(1)

            return

        # ===== PID CONTROL =====
        error_diff = error_x - self.prev_error

        twist.angular.z = -(self.kp * error_x + self.kd * error_diff)
        self.prev_error = error_x

        # clamp
        twist.angular.z = max(min(twist.angular.z, 0.3), -0.3)

        # forward speed scaling
        if error_y > self.GRIP_TOL_Y:
            twist.linear.x = max(0.02, min(0.08, 0.00001 * area))
        else:
            twist.linear.x = 0.0

        # dead zone
        if abs(error_x) < self.DEAD_ZONE:
            twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

        cv2.imshow("YOLO", frame)
        cv2.waitKey(1)


def main():
    rclpy.init()
    node = ObjectFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
