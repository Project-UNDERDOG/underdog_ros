""" Control the position of each foot. """

from typing import TYPE_CHECKING
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from step_controller_helper import StepControllerHelper

if TYPE_CHECKING:
    from msg._foot_position import FootPosition
    from msg._foot_position_set import FootPositionSet
else:
    from underdog_interfaces.msg import FootPositionSet

class StepControllerNode(Node):
    """
    Translate the command velocity of the robot to foot positions.
    """
    def __init__(self, config):
        """
        Initialize the Node, subscriber, publisher, helper and timer.

        Args:
            config (dict): PATH and initial t_scale values.
        """
        # Initialize the Node.
        super().__init__("step_controller_node")

        # Subscribe to the command velocity.
        self.cmd_vel_subscriber = self.create_subscription(
            Twist, "cmd_vel", self.handle_cmd_vel, 10)

        # Publish the foot positions.
        self.foot_position_publisher = self.create_publisher(
            FootPositionSet, "foot_position_set", 10)

        # Initialize the helper.
        self.helper = StepControllerHelper(config["t_scale"], config["path"])

        # Create the timer.
        self.timer = self.create_timer(0.01, self.run_loop)


    def handle_cmd_vel(self, msg: Twist):
        """
        Take in the command velocity and
        use it to update the path of the feet.

        Args:
            msg (Twist): The command velocity of robot
            where linear.x = 1 means walk forward at 1 meter per second,
            linear.y =  means strafe left at 1 meter per second,
            and angular.z = 1 means turn left at 1 radian per second.
        """

    def run_loop(self):
        """
        Execute all actions that need to happen
        each iteration of the Node's loop.
        """
        self.publish_foot_position()

    def publish_foot_position(self):
        """
        Calculate what the current foot positions should be and publish them.
        """
        # Find the current time.
        time = self.get_clock().now()


def main():
    """
    Run the StepControllerNode.
    """
    with open("config.yaml", "r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    rclpy.init()
    step_controller_node = StepControllerNode(config)

    rclpy.spin(step_controller_node)

    step_controller_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
