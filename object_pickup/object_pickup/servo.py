import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys
import termios
import tty


class GripperKeyboard(Node):

    def __init__(self):
        super().__init__('gripper_keyboard')

        self.pub = self.create_publisher(String, '/gripper_cmd', 10)

        self.get_logger().info("🎮 Press 'o' to OPEN, 'p' to CLOSE, 'q' to quit")

    def get_key(self):
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return ch

    def run(self):
        while True:
            key = self.get_key()

            msg = String()

            if key == 'o':
                msg.data = "OPEN"
                self.pub.publish(msg)
                print("OPEN")

            elif key == 'p':
                msg.data = "CLOSE"
                self.pub.publish(msg)
                print("CLOSE")

            elif key == 'h':
                msg.data = "HALF"
                self.pub.publish(msg)
                print("HALF")

            elif key == 'q':
                print("Exiting...")
                break


def main():
    rclpy.init()
    node = GripperKeyboard()

    try:
        node.run()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
