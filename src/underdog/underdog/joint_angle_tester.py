"""
quick and dirty test node that sends a set of joint angles to the JointAngleSender
"""

import time
import rclpy
from rclpy.node import Node
from underdog_interfaces.msg import ServoAnglesSet, ServoAngles

class JointAngleTester(Node):
    def __init__(self):
        super().__init__('joint_angle_tester')
        self.tx_pub = self.create_publisher(ServoAnglesSet, 'servo_angles_set', 10)
        self.timer = self.create_timer(0.01, self.send_test_angles)

    def send_test_angles(self):
        msg = ServoAnglesSet()
        for leg_id in range(1,5):
            leg_angles = ServoAngles()
            leg_angles.leg_id = leg_id
            leg_angles.hip_servo_angle = 30.0*leg_id
            leg_angles.thigh_servo_angle = 90.0
            leg_angles.calf_servo_angle = time.monotonic() * 100 % 180
            msg.servo_angles_list.append(leg_angles)
        self.tx_pub.publish(msg)
        # self.get_logger().info(f"Published test servo angles (calf angle: {msg.servo_angles_list[0].calf_servo_angle})")

def main(args=None):
    rclpy.init(args=args)
    node = JointAngleTester()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()