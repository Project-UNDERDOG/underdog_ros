"""
Contains the teleop node.
"""

import yaml
import threading
from inputs import get_key, get_gamepad
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped
from ament_index_python.packages import get_package_share_directory

class TeleopNode(Node):
    """
    Control the command velocity of the robot with a keyboard and/or controller.

    Attributes:
        JOYSTICK_TOLERANCE (int): The largest joystick position
            absolute value that will count as zero.
        NORMALIZE_JOYSTICK (float): Multiply joystick inputs by this
            to get them in the range [-1, 1].
        max_x (float): The maximum absolute value of the command velocity's linear.x.
        max_y (float): The maximum absolute value of the command velocity's linear.y.
        max_z (float): The maximum absolute value of the command velocity's angular.z.
        max_pitch (float): The maximum absolute value of the command angle's y.
        max_roll (float): The maximum absolute value of the command angle's x.
        prance_height (float): The additional height the robot's feet
            will move by in the z direction while prancing.
        max_stoop_height (float): How much lower the robot will go when it stoops down.
        gamepad_e_stop (bool): Is the controller disabled?
        states (dict): The states of each button and joystick on the keyboard and controller.
    """
    JOYSTICK_TOLERANCE = 300
    NORMALIZE_JOYSTICK = 1.0 / (32768 - JOYSTICK_TOLERANCE)
    NORMALIZE_TRIGGER = 1.0 / 255

    def __init__(self, config):
        """
        Initialize the node, command velocity publisher, and state of the controller.

        Args:
            config (dict): The maximum speeds the robot can go in each direction
            and the maximum absolute value of pitch.
        """
        # Initialize the node.
        super().__init__("teleop_node")

        # Initialize the command velocity publisher.
        self.cmd_vel_pub = self.create_publisher(
            Twist, "cmd_vel", 10
        )

        # Initialize the command pitch publisher.
        self.cmd_angle_pub = self.create_publisher(
            PointStamped, "cmd_angle", 10
        )

        # Initialize the maximum speeds.
        self.max_x = config["max_x"]
        self.max_y = config["max_y"]
        self.max_z = config["max_z"]
        self.max_pitch = config["max_pitch"]
        self.max_roll = config["max_roll"]
        self.prance_height = config["prance_height"]
        self.max_stoop_height = config["max_stoop_height"]

        # Enable the controller.
        self.gamepad_e_stop = False

        # Initialize the callback timer.
        self.timer = self.create_timer(0.1, self.run_loop)

        # Initialize threads to keep track of the state of the controller and keyboard.
        self.states = {}
        self._gamepad_thread = threading.Thread(target=self.gamepad_listen, daemon=True)
        self._gamepad_thread.start()
        self._key_thread = threading.Thread(target=self.key_listen, daemon=True)
        self._key_thread.start()

    def run_loop(self):
        """
        Publish the command velocity and pitch.
        """
        # Check if the E stop has been pressed.
        if self.get_state("KEY_BACKSPACE"):
            self.gamepad_e_stop = True
        elif self.get_state("KEY_ENTER"):
            self.gamepad_e_stop = False

        # Publish the command velocity and angle.
        self.publish_cmd_vel()
        self.publish_cmd_angle()

    def gamepad_listen(self):
        """
        Listen for updates from the controller
        and update self.states with the new information.
        """
        while True:
            for update in get_gamepad():
                if update.ev_type != "Sync":
                    self.states[update.code] = update.state
                    #print(f"{update.code}: {update.state}")

    def key_listen(self):
        """
        Listen for updates from the keyboard
        and update self.states with the new information.
        """
        while True:
            for update in get_key():
                if update.ev_type != "Misc":
                    self.states[update.code] = update.state
                    #print(f"{update.code}: {update.state}")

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
        elif self.gamepad_e_stop:
            pass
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
        elif self.gamepad_e_stop:
            pass
        elif y_joy - self.JOYSTICK_TOLERANCE > 0:
            cmd_vel.linear.y = -(y_joy - self.JOYSTICK_TOLERANCE
                                 ) * self.NORMALIZE_JOYSTICK * self.max_y
        elif y_joy + self.JOYSTICK_TOLERANCE < 0:
            cmd_vel.linear.y = -(y_joy + self.JOYSTICK_TOLERANCE
                                 ) * self.NORMALIZE_JOYSTICK * self.max_y

        # Update the linear.z value of the command velocity.
        if self.get_state("KEY_LEFTSHIFT") or (
            self.get_state("BTN_THUMBR") and not self.gamepad_e_stop
        ):
            cmd_vel.linear.z = self.prance_height

        # Update the angular.z value of the command velocity.
        if self.get_state("KEY_Q"):
            cmd_vel.angular.z = self.max_z
        elif self.get_state("KEY_E"):
            cmd_vel.angular.z = -self.max_z
        elif self.gamepad_e_stop:
            pass
        else:
            cmd_vel.angular.z += (
                self.get_state("ABS_Z") * self.max_z * self.NORMALIZE_TRIGGER
            )
            cmd_vel.angular.z -= (
                self.get_state("ABS_RZ") * self.max_z * self.NORMALIZE_TRIGGER
            )

        # Publish the command velocity.
        self.cmd_vel_pub.publish(cmd_vel)

    def publish_cmd_angle(self):
        """
        Update the command angle with the state of the keyboard and controller.
        """
        # Make a point stamped.
        cmd_angle = PointStamped()

        # Set its pitch (y) value.
        pitch_joy = self.get_state("ABS_Y")
        if self.get_state("KEY_UP"):
            cmd_angle.point.y = self.max_pitch
        elif self.get_state("KEY_DOWN"):
            cmd_angle.point.y = -self.max_pitch
        elif self.gamepad_e_stop:
            pass
        elif pitch_joy - self.JOYSTICK_TOLERANCE > 0:
            cmd_angle.point.y = -(pitch_joy - self.JOYSTICK_TOLERANCE
                               ) * self.NORMALIZE_JOYSTICK * self.max_pitch
        elif pitch_joy + self.JOYSTICK_TOLERANCE < 0:
            cmd_angle.point.y = -(pitch_joy + self.JOYSTICK_TOLERANCE
                               ) * self.NORMALIZE_JOYSTICK * self.max_pitch

        # Set its roll (x) value.
        roll_joy = self.get_state("ABS_X")
        if self.get_state("KEY_LEFT"):
            cmd_angle.point.x = self.max_roll
        elif self.get_state("KEY_RIGHT"):
            cmd_angle.point.x = -self.max_roll
        elif self.gamepad_e_stop:
            pass
        elif roll_joy - self.JOYSTICK_TOLERANCE > 0:
            cmd_angle.point.x = -(roll_joy - self.JOYSTICK_TOLERANCE
                                ) * self.NORMALIZE_JOYSTICK * self.max_roll
        elif roll_joy + self.JOYSTICK_TOLERANCE < 0:
            cmd_angle.point.x = -(roll_joy + self.JOYSTICK_TOLERANCE
                                ) * self.NORMALIZE_JOYSTICK * self.max_roll

        # Set its height (z) value.
        if self.get_state("KEY_RIGHTSHIFT"):
            cmd_angle.point.z = self.max_stoop_height
        elif self.get_state("BTN_WEST") and not self.gamepad_e_stop: # Y
            cmd_angle.point.z = self.max_stoop_height / 3
        elif self.get_state("BTN_NORTH") and not self.gamepad_e_stop: # X
            cmd_angle.point.z = self.max_stoop_height / 2
        elif self.get_state("BTN_SOUTH") and not self.gamepad_e_stop: # A
            cmd_angle.point.z = self.max_stoop_height
        elif self.get_state("BTN_EAST") and not self.gamepad_e_stop: # B
            cmd_angle.point.z = self.max_stoop_height / -3

        self.cmd_angle_pub.publish(cmd_angle)


def main():
    """
    Run the teleop node.
    """
    share_dir = get_package_share_directory('underdog')
    config_path = share_dir + '/config/teleop_config.yaml'

    with open(config_path, "r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    rclpy.init()
    step_controller_node = TeleopNode(config)

    rclpy.spin(step_controller_node)

    step_controller_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
