""" Control the position of each foot. """

import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from ament_index_python.packages import get_package_share_directory
from underdog.step_controller_helper import StepControllerHelper
from underdog_interfaces.msg import FootPosition, FootPositionSet

class StepControllerNode(Node):
    """
    Translate the command velocity of the robot to foot positions.

    Attributes:
        last_loop_time (Time): The time since
        the last loop iteration was run in seconds.
    """
    def __init__(self, config):
        """
        Initialize the Node, subscriber, publisher, helper, timer, and last_loop_time.

        Args:
            config (dict): The parameters for the node.
        """
        # Initialize the Node.
        super().__init__("step_controller_node")

        # Subscribe to the command velocity.
        self.cmd_vel_subscriber = self.create_subscription(
            Twist, "cmd_vel", self.handle_cmd_vel, 10)

        # Subscribe to the command pitch.
        self.cmd_angle_subscriber = self.create_subscription(
            PointStamped, "cmd_angle", self.handle_cmd_angle, 10
        )

        # Publish the foot positions.
        self.foot_position_publisher = self.create_publisher(
            FootPositionSet, "foot_position_set", 10)

        # Initialize the helper.
        self.helper = StepControllerHelper(config)

        # Create the timer.
        self.timer = self.create_timer(0.01, self.run_loop)

        # Initialize last_loop_time.
        self.last_loop_time = self.get_clock().now().nanoseconds * 1e-9

    def handle_cmd_vel(self, msg: Twist):
        """
        Update the target velocity to match the command velocity.

        Args:
            msg (Twist): The command velocity of robot
            where linear.x = 1 means walk forward at 1 meter per second,
            linear.y = 1 means strafe left at 1 meter per second,
            linear.z = 1 means prance with a height of 1 meter,
            and angular.z = 1 means turn left at 1 radian per second.
        """
        self.helper.set_target_vel(
            msg.linear.x, msg.linear.y, msg.angular.z
        )
        self.helper.target_prance_height = msg.linear.z

    def handle_cmd_angle(self, msg):
        """
        Update the target body angles and stoop height to match the command angle.

        Args:
            msg (PointStamped): The command angle of the body.
        """
        self.helper.target_pitch = msg.point.y
        self.helper.target_roll = msg.point.x
        self.helper.target_stoop_height = msg.point.z

    def run_loop(self):
        """
        Execute all actions that need to happen
        each iteration of the Node's loop.
        """
        # Update the helper
        current_time = self.get_clock().now().nanoseconds * 1e-9
        dt = current_time - self.last_loop_time
        self.last_loop_time = current_time
        if dt > 0.014:
            self.get_logger().warn(f"Warning! Step controller node took {dt} seconds to loop")
        self.helper.increment_velocity(dt)
        self.helper.increment_angle(dt)

        # Publish the foot positions
        self.publish_foot_position()

    def publish_foot_position(self):
        """
        Calculate what the current foot positions should be and publish them.
        """
        # Find the current time.
        time = self.get_clock().now().nanoseconds * 1e-9

        # Find the foot positions.
        fl, bl, br, fr = self.helper.trot(time)
        foot_positions = self.compile_foot_position_set(fl, bl, br, fr)

        # Publish the foot positions.
        self.foot_position_publisher.publish(foot_positions)

    def compile_foot_position_set(self, fl_pos, bl_pos, br_pos, fr_pos):
        """
        Convert four tuples to FootPositionSet.

        Args:
            fl_pos (Point): x, y, & z coordinates of the front left foot's position.
            bl_pos (Point): x, y, & z coordinates of the back left foot's position.
            br_pos (Point): x, y, & z coordinates of the back right foot's position.
            fr_pos (Point): x, y, & z coordinates of the front right foot's position.
        
        Returns:
            foot_positions: The same inputted foot positions now as a FootPositionSet.
        """
        fl_foot = FootPosition()
        fl_foot.foot_position = fl_pos
        fl_foot.header.stamp = self.get_clock().now().to_msg()
        fl_foot.leg_id = FootPosition.FRONT_LEFT

        bl_foot = FootPosition()
        bl_foot.foot_position = bl_pos
        bl_foot.header.stamp = self.get_clock().now().to_msg()
        bl_foot.leg_id = FootPosition.BACK_LEFT

        br_foot = FootPosition()
        br_foot.foot_position = br_pos
        br_foot.header.stamp = self.get_clock().now().to_msg()
        br_foot.leg_id = FootPosition.BACK_RIGHT

        fr_foot = FootPosition()
        fr_foot.foot_position = fr_pos
        fr_foot.header.stamp = self.get_clock().now().to_msg()
        fr_foot.leg_id = FootPosition.FRONT_RIGHT

        foot_positions = FootPositionSet()
        foot_positions.foot_position_list = [
            fl_foot, bl_foot, br_foot, fr_foot
        ]
        return foot_positions


def main():
    """
    Run the StepControllerNode.
    """
    share_dir = get_package_share_directory('underdog')
    gait_path = share_dir + '/config/gait_config.yaml'
    mechanical_path = share_dir + '/config/mechanical_config.yaml'
    ik_path = share_dir + '/config/ik_config.yaml'
    animation_path = share_dir + '/config/balanced_foot_animation.yaml'

    with open(gait_path, "r", encoding="utf-8") as file:
        gait_params = yaml.safe_load(file)

    with open(mechanical_path, "r", encoding="utf-8") as file:
        physical_constants = yaml.safe_load(file)

    with open(ik_path, "r", encoding="utf-8") as file:
        ik_config = yaml.safe_load(file)

    with open(animation_path, "r", encoding="utf-8") as file:
        animation_config = yaml.safe_load(file)

    rclpy.init()
    step_controller_node = StepControllerNode(
        gait_params | physical_constants | ik_config | animation_config)

    rclpy.spin(step_controller_node)

    step_controller_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
