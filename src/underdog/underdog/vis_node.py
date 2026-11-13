import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from underdog_interfaces.msg import FootPositionSet, FootPosition, ServoAngles, ServoAnglesSet, LegAngles, LegAnglesSet
from geometry_msgs.msg import PointStamped


class VisNode(Node):
    def __init__(self):
        super().__init__('vis_node')

        self.foot_position_set = self.create_subscription(
            FootPositionSet,
            'foot_position_set',
            self.foot_position_set_callback,
            10,
        )
        self.leg_angle_set = self.create_subscription(
            LegAnglesSet,
            'leg_angles_set',
            self.leg_angle_set_callback,
            10,
        )
        self.servo_angle_set = self.create_subscription(
            ServoAnglesSet,
            'servo_angle_set',
            self.servo_angle_set_callback,
            10
        )

        self.foot_pos_publisher = self.create_publisher(
              PointStamped,
              'foot_pos',
              10
        )
        self.leg_angle_publisher = self.create_publisher(
                PointStamped,
                'leg_ang',
                10
        )
        self.servo_angle_publisher = self.create_publisher(
                PointStamped,
                'serv_ang',
                10
        )

    def foot_position_set_callback(self, msg: FootPositionSet) -> None:
        for foot in msg.foot_position_list:
            if foot.leg_id == FootPosition.BACK_RIGHT:
                p = PointStamped()
                p.header.frame_id = 'map'
                p.point.x = foot.foot_position.x
                p.point.y = foot.foot_position.y
                p.point.z = foot.foot_position.z
                print(p)
                self.foot_pos_publisher.publish(p)
                

    def leg_angle_set_callback(self, msg: LegAnglesSet) -> None:
        pass

    def servo_angle_set_callback(self, msg: ServoAnglesSet) -> None:
        pass


def main(args=None) -> None:
	rclpy.init(args=args)
	node = VisNode()
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		pass
	finally:
		node.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()
