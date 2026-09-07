import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


LINEAR_SPEED = 50.0
ANGULAR_SPEED = 80.0


class KeyboardControlNode(Node):

    def __init__(self):
        super().__init__('keyboard_control_node')

        self.publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
        )

        self.get_logger().info(
            '\n'
            '舵轮 AGV 键盘控制\n'
            '---------------------\n'
            'W：前进\n'
            'S：后退\n'
            'A：向左横移\n'
            'D：向右横移\n'
            'Q：逆时针旋转\n'
            'E：顺时针旋转\n'
            '空格：停止\n'
            'Ctrl+C：退出'
        )

    def publish_velocity(self, vx, vy, wz):
        message = Twist()

        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)

        self.publisher.publish(message)

        self.get_logger().info(
            f'速度指令：vx={vx:.2f} m/s, '
            f'vy={vy:.2f} m/s, '
            f'wz={wz:.2f} rad/s'
        )

    def stop(self):
        self.publish_velocity(0.0, 0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControlNode()

    old_terminal_settings = termios.tcgetattr(sys.stdin)

    # 当前持续生效的速度状态。
    x_speed = 0.0
    y_speed = 0.0
    z_speed = 0.0

    try:
        tty.setraw(sys.stdin.fileno())

        while rclpy.ok():
            key = sys.stdin.read(1).lower()

            if key == '\x03':
                break

            # 设置前后速度。
            if key == 'w':
                x_speed = LINEAR_SPEED
            elif key == 's':
                x_speed = -LINEAR_SPEED
            elif key == 'x':
                x_speed = 0.0

            # 设置左右横移速度。
            elif key == 'a':
                y_speed = LINEAR_SPEED
            elif key == 'd':
                y_speed = -LINEAR_SPEED
            elif key == 'c':
                y_speed = 0.0

            # 设置旋转速度。
            elif key == 'q':
                z_speed = ANGULAR_SPEED
            elif key == 'e':
                z_speed = -ANGULAR_SPEED
            elif key == 'z':
                z_speed = 0.0

            # 空格停止全部运动。
            elif key == ' ':
                x_speed = 0.0
                y_speed = 0.0
                z_speed = 0.0

            # 只有有效控制按键才发布消息。
            else:
                continue

            node.publish_velocity(
                x_speed,
                y_speed,
                z_speed,
            )

            rclpy.spin_once(node, timeout_sec=0.0)

    finally:
        node.stop()

        termios.tcsetattr(
            sys.stdin,
            termios.TCSADRAIN,
            old_terminal_settings,
        )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()