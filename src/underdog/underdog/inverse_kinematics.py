import rclpy
from rclpy.node import Node
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from msg._foot_position import FootPosition
    from msg._foot_position_set import FootPositionSet
    from msg._servo_angles import ServoAngles
    from msg._servo_angles_set import ServoAnglesSet
    from msg._leg_angles import LegAngles
    from msg._leg_angles_set import LegAnglesSet
else:
    from underdog_interfaces.msg import FootPositionSet, ServoAngles, ServoAnglesSet, LegAngles, LegAnglesSet


class InverseKinematicsNode(Node):
    def __init__(self):
        super().__init__("inverse_kinematics_node")

        # TODO: set qos profile
        self.LegAnglesSubscriber = self.create_subscription(FootPositionSet, "foot_position_set", self.handel_foot_positions, 10)
        self.servo_angle_publisher = self.create_publisher(ServoAnglesSet, "servo_angles_set", 10)
        self.leg_angle_publisher = self.create_publisher(LegAnglesSet, "leg_angles_set", 10)

    def handel_foot_positions(self, msg: FootPositionSet):
        for foot in msg.foot_position_list:
            foot: FootPosition
            




def main():
    rclpy.init()
    ik_node = InverseKinematicsNode()

    rclpy.spin(ik_node)

    ik_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()