""" Control the position of each foot. """

from typing import TYPE_CHECKING
import yaml
import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from geometry_msgs.msg import Twist, Point, PointStamped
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
            config (dict): The attributes of the helper.
        """
        # Initialize the Node.
        super().__init__("step_controller_node")

        # Subscribe to the command velocity.
        self.cmd_vel_subscriber = self.create_subscription(
            Twist, "cmd_vel", self.handle_cmd_vel, 10)

        # Publish the foot positions.
        self.foot_position_publisher = self.create_publisher(
            PointStamped, "foot_position_set", 10)

        # Initialize the helper.
        self.helper = StepControllerHelper(
            config["t_scale"], config["path"], config["acceleration"], config["offsets"]
        )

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
            linear.y =  means strafe left at 1 meter per second,
            and angular.z = 1 means turn left at 1 radian per second.
        """
        self.helper.set_target_vel(
            msg.linear.x, msg.linear.y, msg.angular.z
        )

    def run_loop(self):
        """
        Execute all actions that need to happen
        each iteration of the Node's loop.
        """
        # Update the helper
        current_time = self.get_clock().now().nanoseconds * 1e-9
        dt = current_time - self.last_loop_time
        self.last_loop_time = current_time
        if dt > 0.011:
            print(f"Warning! Step controller node took {dt} seconds to loop")
        self.helper.increment_velocity(dt)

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
        foot_positions = PointStamped()
        foot_positions.point = fl
        foot_positions.header = Header()
        foot_positions.header.stamp = self.get_clock().now().to_msg()
        foot_positions.header.frame_id = 'map'
        #foot_positions = self.compile_foot_position_set(fl, bl, br, fr)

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
        fl_foot.header.stamp = self.get_clock().now()
        fl_foot.leg_id = FootPosition.FRONT_LEFT

        bl_foot = FootPosition()
        bl_foot.foot_position = bl_pos
        bl_foot.header.stamp = self.get_clock().now()
        bl_foot.leg_id = FootPosition.BACK_LEFT

        br_foot = FootPosition()
        br_foot.foot_position = br_pos
        br_foot.header.stamp = self.get_clock().now()
        br_foot.leg_id = FootPosition.BACK_RIGHT

        fr_foot = FootPosition()
        fr_foot.foot_position = fr_pos
        fr_foot.header.stamp = self.get_clock().now()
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
    with open("src/underdog/config/config.yaml", "r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    rclpy.init()
    step_controller_node = StepControllerNode(config)

    rclpy.spin(step_controller_node)

    step_controller_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
