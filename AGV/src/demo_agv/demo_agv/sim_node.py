import math
import os
import time

import mujoco
import mujoco.viewer
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node


WHEEL_RADIUS = 0.10

# 各舵轮相对 base_link 中心的位置：(x, y)
WHEEL_POSITIONS = {
    'front_left': (0.30, 0.22),
    'front_right': (0.30, -0.22),
    'rear_left': (-0.30, 0.22),
    'rear_right': (-0.30, -0.22),
}


def normalize_angle(angle):
    """把角度限制到 [-pi, pi)。"""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class AgvSimulationNode(Node):

    def __init__(self):
        super().__init__('agv_simulation_node')

        model_path = os.path.join(
            get_package_share_directory('demo_agv'),
            'models',
            'agv.xml',
        )

        self.get_logger().info(f'加载模型：{model_path}')

        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)

        # 保存每个执行器在 data.ctrl 数组中的编号。
        self.steer_actuator_ids = {}
        self.wheel_actuator_ids = {}

        # 保存转向关节在 data.qpos 数组中的位置。
        self.steer_qpos_addresses = {}

        for wheel_name in WHEEL_POSITIONS:
            steer_actuator_name = f'{wheel_name}_steer_actuator'
            wheel_actuator_name = f'{wheel_name}_wheel_actuator'
            steer_joint_name = f'{wheel_name}_steer_joint'

            self.steer_actuator_ids[wheel_name] = (
                self.model.actuator(steer_actuator_name).id
            )
            self.wheel_actuator_ids[wheel_name] = (
                self.model.actuator(wheel_actuator_name).id
            )

            joint_id = self.model.joint(steer_joint_name).id
            self.steer_qpos_addresses[wheel_name] = (
                self.model.jnt_qposadr[joint_id]
            )

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10,
        )

        self.get_logger().info('MuJoCo AGV 仿真节点已启动')
        self.get_logger().info('正在等待 /cmd_vel 速度指令')

    def cmd_vel_callback(self, message):
        """接收底盘目标速度并计算四个舵轮的控制量。"""
        vx = message.linear.x
        vy = message.linear.y
        wz = message.angular.z

        self.set_swerve_command(vx, vy, wz)

    def set_swerve_command(self, vx, vy, wz):
        """将底盘速度转换为每个舵轮的转角和轮速。"""

        # 全零指令：停止所有车轮，保持当前转向角。
        if (
            abs(vx) < 1e-6
            and abs(vy) < 1e-6
            and abs(wz) < 1e-6
        ):
            for wheel_name in WHEEL_POSITIONS:
                wheel_id = self.wheel_actuator_ids[wheel_name]
                self.data.ctrl[wheel_id] = 0.0
            return

        for wheel_name, (wheel_x, wheel_y) in WHEEL_POSITIONS.items():
            # 刚体速度公式：
            # 每个轮子速度 = 底盘平移速度 + 旋转产生的速度
            wheel_vx = vx - wz * wheel_y
            wheel_vy = vy + wz * wheel_x

            target_angle = math.atan2(wheel_vy, wheel_vx)

            linear_speed = math.hypot(wheel_vx, wheel_vy)
            target_wheel_speed = linear_speed / WHEEL_RADIUS

            # 获取当前实际转向角。
            qpos_address = self.steer_qpos_addresses[wheel_name]
            current_angle = self.data.qpos[qpos_address]

            # 舵轮优化：
            # 如果目标方向需要转动超过90度，就把轮子方向反转，
            # 同时让驱动轮反转，得到相同的底盘运动方向。
            angle_error = normalize_angle(target_angle - current_angle)

            if angle_error > math.pi / 2.0:
                target_angle = normalize_angle(target_angle - math.pi)
                target_wheel_speed = -target_wheel_speed
            elif angle_error < -math.pi / 2.0:
                target_angle = normalize_angle(target_angle + math.pi)
                target_wheel_speed = -target_wheel_speed

            steer_id = self.steer_actuator_ids[wheel_name]
            wheel_id = self.wheel_actuator_ids[wheel_name]

            self.data.ctrl[steer_id] = target_angle
            self.data.ctrl[wheel_id] = target_wheel_speed

    def step_simulation(self):
        mujoco.mj_step(self.model, self.data)

    def stop_wheels(self):
        for wheel_name in WHEEL_POSITIONS:
            wheel_id = self.wheel_actuator_ids[wheel_name]
            self.data.ctrl[wheel_id] = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = AgvSimulationNode()

    timestep = node.model.opt.timestep

    try:
        with mujoco.viewer.launch_passive(
            node.model,
            node.data,
        ) as viewer:
            while rclpy.ok() and viewer.is_running():
                step_start = time.monotonic()

                # 处理一次 /cmd_vel 消息。
                rclpy.spin_once(node, timeout_sec=0.0)

                # 推进一次 MuJoCo 物理仿真。
                node.step_simulation()

                # 将最新仿真状态同步到 Viewer。
                viewer.sync()

                # 尽量保持真实时间速度。
                elapsed = time.monotonic() - step_start
                remaining = timestep - elapsed

                if remaining > 0.0:
                    time.sleep(remaining)

    except KeyboardInterrupt:
        pass
    finally:
        node.stop_wheels()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()