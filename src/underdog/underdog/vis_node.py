from ament_index_python import get_package_share_directory
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import yaml

from underdog_interfaces.msg import FootPositionSet, FootPosition, ServoAngles, ServoAnglesSet, LegAngles, LegAnglesSet
from geometry_msgs.msg import PointStamped


class VisNode(Node):
    def __init__(self, config):
        super().__init__('vis_node')

        self.corners = config["cor_offsets"]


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

        self.foot_pos_fl_publisher = self.create_publisher(
              PointStamped,
              'foot_pos_fl',
              10
        )
        self.foot_pos_bl_publisher = self.create_publisher(
                PointStamped,
                'foot_pos_bl',
                10
        )
        self.foot_pos_br_publisher = self.create_publisher(
                PointStamped,
                'foot_pos_br',
                10
        )
        self.foot_pos_fr_publisher = self.create_publisher(
                PointStamped,
                'foot_pos_fr',
                10
        )

    def foot_position_set_callback(self, msg: FootPositionSet) -> None:
        for foot in msg.foot_position_list:
            base = self.corners[foot.leg_id-1]
            match foot.leg_id:
                case FootPosition.FRONT_LEFT:
                    p = self.prepare_point(foot);
                    self.foot_pos_fl_publisher.publish(p)
                case FootPosition.BACK_LEFT:
                    p = self.prepare_point(foot);
                    self.foot_pos_bl_publisher.publish(p)
                case FootPosition.BACK_RIGHT:
                    p = self.prepare_point(foot);
                    self.foot_pos_br_publisher.publish(p)
                case FootPosition.FRONT_RIGHT:
                    p = self.prepare_point(foot);
                    self.foot_pos_fr_publisher.publish(p)
                

    def prepare_point(self, foot):
        base = self.corners[foot.leg_id-1]
        p = PointStamped()
        p.header.frame_id = 'map'
        p.point.x = foot.foot_position.x + base[0]
        p.point.y = foot.foot_position.y + base[1]
        p.point.z = foot.foot_position.z
        return p

    def leg_angle_set_callback(self, msg: LegAnglesSet) -> None:
        pass

    def servo_angle_set_callback(self, msg: ServoAnglesSet) -> None:
        pass


def main(args=None) -> None:
    share_dir = get_package_share_directory('underdog')
    mechanical_path = share_dir + '/config/mechanical_config.yaml'

    with open(mechanical_path, "r", encoding="utf-8") as file:
            physical_constants = yaml.safe_load(file)
    
    rclpy.init(args=args)
    node = VisNode(physical_constants)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
	main()
