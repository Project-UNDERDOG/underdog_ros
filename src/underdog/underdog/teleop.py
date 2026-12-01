"""
Contains the teleop node.
"""

import yaml
import threading
from inputs import get_key, get_gamepad
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ament_index_python.packages import get_package_share_directory

class TeleopNode(Node):
    """
    Control the command velocity of the robot with a keyboard and/or controller.

    Attributes:
        JOYSTICK_TOLERANCE (int): The largest joystick position absolute value that will count as zero.
        NORMALIZE_JOYSTICK (float): Multiply joystick inputs by this to get them in the range [-1, 1].
        max_x (float): The maximum absolute value of the command velocity's linear.x.
        max_y (float): The maximum absolute value of the command velocity's linear.y.
        max_z (float): The maximum absolute value of the command velocity's angular.z.
        states (dict): The states of each button and joystick on the keyboard and controller.
    """
    JOYSTICK_TOLERANCE = 200
    NORMALIZE_JOYSTICK = 1.0 / (32768 - JOYSTICK_TOLERANCE)

    def __init__(self, max_speeds):
        """
        Initialize the node, command velocity publisher, and state of the controller.

        Args:
            max_speeds (dict): The maximum speeds the robot can go in each direction.
        """
        # Initialize the node.
        super().__init__("teleop_node")

        # Initialize the command velocity publisher.
        self.cmd_vel_pub = self.create_publisher(
            Twist, "cmd_vel", 10
        )

        # Initialize the maximum speeds.
        self.max_x = max_speeds["linear_x"]
        self.max_y = max_speeds["linear_y"]
        self.max_z = max_speeds["angular_z"]

        # Initialize the callback timer.
        self.timer = self.create_timer(0.1, self.publish_cmd_vel)

        # Initialize threads to keep track of the state of the controller and keyboard.
        self.states = {}
        self._gamepad_thread = threading.Thread(target=self.gamepad_listen, daemon=True)
        self._gamepad_thread.start()
        self._key_thread = threading.Thread(target=self.key_listen, daemon=True)
        self._key_thread.start()

    def gamepad_listen(self):
        """
        Listen for updates from the controller
        and update self.states with the new information.
        """
        while True:
            for update in get_gamepad():
                if update.ev_type != "Sync":
                    self.states[update.code] = update.state

    def key_listen(self):
        """
        Listen for updates from the keyboard
        and update self.states with the new information.
        """
        while True:
            for update in get_key():
                if update.ev_type != "Misc":
                    self.states[update.code] = update.state

    def get_state(self, key):
        """
        Find the state of any key or joystick on the keyboard or controller.
        If its state isn't in self.states assume it's 0.

        Args:
            key (string): The key code that represents
            the key or joystick to find the state of
        
        Returns:
            int: The state of the key or joystick.
        """
        try:
            return self.states[key]
        except KeyError:
            return 0

    def publish_cmd_vel(self):
        """
        Update the command velocity with the state of the keyboard and controller
        and publish an updated command velocity.
        """
        # Initialize a command velocity Twist.
        cmd_vel = Twist()

        # Update the linear.x value of the command velocity.
        x_joy = self.get_state("ABS_RY") # The joystick value that controls linear.x.
        if self.get_state("KEY_W"):
            cmd_vel.linear.x = self.max_x
        elif self.get_state("KEY_S"):
            cmd_vel.linear.x = -self.max_x
        elif x_joy - self.JOYSTICK_TOLERANCE > 0:
            cmd_vel.linear.x = -(x_joy - self.JOYSTICK_TOLERANCE
                                 ) * self.NORMALIZE_JOYSTICK * self.max_x
        elif x_joy + self.JOYSTICK_TOLERANCE < 0:
            cmd_vel.linear.x = -(x_joy + self.JOYSTICK_TOLERANCE
                                 ) * self.NORMALIZE_JOYSTICK * self.max_x

        # Update the linear.y value of the command velocity.
        y_joy = self.get_state("ABS_RX") # The joystick value that controls linear.y.
        if self.get_state("KEY_A"):
            cmd_vel.linear.y = self.max_y
        elif self.get_state("KEY_D"):
            cmd_vel.linear.y = -self.max_y
        elif y_joy - self.JOYSTICK_TOLERANCE > 0:
            cmd_vel.linear.y = -(y_joy - self.JOYSTICK_TOLERANCE
                                 ) * self.NORMALIZE_JOYSTICK * self.max_y
        elif y_joy + self.JOYSTICK_TOLERANCE < 0:
            cmd_vel.linear.y = -(y_joy + self.JOYSTICK_TOLERANCE
                                 ) * self.NORMALIZE_JOYSTICK * self.max_y

        # Update the angular.z value of the command velocity.
        z_joy = self.get_state("ABS_X") # The joystick value that controls angular.z.
        if self.get_state("KEY_Q"):
            cmd_vel.angular.z = self.max_z
        elif self.get_state("KEY_E"):
            cmd_vel.angular.z = -self.max_z
        elif z_joy - self.JOYSTICK_TOLERANCE > 0:
            cmd_vel.angular.z = -(z_joy - self.JOYSTICK_TOLERANCE
                                  ) * self.NORMALIZE_JOYSTICK * self.max_z
        elif z_joy + self.JOYSTICK_TOLERANCE < 0:
            cmd_vel.angular.z = -(z_joy + self.JOYSTICK_TOLERANCE
                                  ) * self.NORMALIZE_JOYSTICK * self.max_z

        # Publish the command velocity.
        self.cmd_vel_pub.publish(cmd_vel)

def main():
    """
    Run the teleop node.
    """
    share_dir = get_package_share_directory('underdog')
    config_path = share_dir + '/config/max_speeds.yaml'

    with open(config_path, "r", encoding="utf-8") as file:
        max_speeds = yaml.safe_load(file)

    rclpy.init()
    step_controller_node = TeleopNode(max_speeds)

    rclpy.spin(step_controller_node)

    step_controller_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
