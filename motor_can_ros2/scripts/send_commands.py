#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import time

class CommandPublisher(Node):
    def __init__(self):
        super().__init__('command_publisher')
        self.pub = self.create_publisher(Float32MultiArray, 'commands', 10)
        self.timer = self.create_timer(1.0, self.send_command)

    def send_command(self):
        msg = Float32MultiArray()
        # 每台电机5个参数，共12台，共60个数据（angle, speed, kp, kd, torque）
        msg.data = []
        for i in range(12):
            msg.data += [0.5, 0.0, 20.0, 1.0, 0.0]  # 示例参数
        self.pub.publish(msg)
        self.get_logger().info('Sent motor commands')

def main(args=None):
    rclpy.init(args=args)
    node = CommandPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

