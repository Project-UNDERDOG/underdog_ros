from typing import List

from numpy import rad2deg
import rclpy
from rclpy.node import Node
import rclpy.time

from underdog.ik_helper import JointLimits, KinematicsHelper, IKSolverError, FootPos
from underdog_interfaces.msg import FootPositionSet, FootPosition, ServoAngles, ServoAnglesSet, LegAngles, LegAnglesSet



class InverseKinematicsNode(Node):
    def __init__(self):
        super().__init__("inverse_kinematics_node")

        # TODO: set qos profile
        self.LegAnglesSubscriber = self.create_subscription(FootPositionSet, "foot_position_set", self.handel_foot_positions, 10)
        self.servo_angle_publisher = self.create_publisher(ServoAnglesSet, "servo_angles_set", 10)
        self.leg_angle_publisher = self.create_publisher(LegAnglesSet, "leg_angles_set", 10)

        L1 = 0.02 # TODO convert to yaml
        L2 = 0.1
        L3 = 0.1
        L4 = 0.04
        tol = 0.03
        limits = JointLimits(-30, 30, -30, 30, -30, 30)
        self.ik_helper = KinematicsHelper(L1, L2, L3, L4, tol, limits)

        self.hip_hight = 0.2

        self.servo_centers = {
            ServoAngles.FRONT_LEFT: [0, 0, 0], 
            ServoAngles.BACK_LEFT: [0, 0, 0],
            ServoAngles.BACK_RIGHT: [0, 0, 0],
            ServoAngles.FRONT_RIGHT: [0, 0, 0]
            }

        self.servo_limits = {
            ServoAngles.FRONT_LEFT: [(0, 180), (75, 180), (90, 180)], 
            ServoAngles.BACK_LEFT: [(0, 180), (75, 180), (90, 180)],
            ServoAngles.BACK_RIGHT: [(0, 180), (75, 180), (90, 180)],
            ServoAngles.FRONT_RIGHT: [(0, 180), (75, 180), (90, 180)]
        }

    def handel_foot_positions(self, msg: FootPositionSet):
        leg_angle_set = self.calculate_leg_angles(msg)
        if leg_angle_set is not None:
            self.publish_leg_angles(leg_angle_set)
            servo_angle_set = self.convert_to_servo(leg_angle_set)
            if servo_angle_set is not None:
                self.publish_servo_angles(servo_angle_set)

    def calculate_leg_angles(self, msg: FootPositionSet):
        leg_angles_set = LegAnglesSet()
        for foot in msg.foot_position_list:
            foot_pos = self.convert_to_hip_frame(foot)

            try:
                angles = self.ik_helper.inverse_kinematics(foot_pos)
            except IKSolverError:
                self.get_logger().error(f"Could not solve IK for leg ID: {foot.leg_id}")
                return None

            leg_angle = LegAngles()
            leg_angle.header.stamp = self.get_clock().now()
            leg_angle.leg_id = foot.leg_id

            leg_angle.theta_1 = angles.theta_1
            leg_angle.theta_2 = angles.theta_2
            leg_angle.theta_3 = angles.theta_3

            leg_angles_set.leg_angles_list.append(leg_angle)

        return leg_angles_set

    def convert_to_servo(self, join_angle_list: LegAnglesSet):
        servo_angle_list = ServoAnglesSet()
        for leg in join_angle_list.leg_angles_list:
            centers = self.servo_centers[leg.leg_id]
            limits = self.servo_limits[leg.leg_id]
            equiv_theta_1 = rad2deg(leg.theta_1)
            equiv_theta_2 = rad2deg(leg.theta_2)
            equiv_theta_3 = rad2deg(leg.theta_3) + equiv_theta_2 + 90

            servo_1_angle = equiv_theta_1 + centers[1]
            servo_2_angle = equiv_theta_2 + centers[2]
            servo_3_angle = equiv_theta_3 + centers[3]

            if servo_1_angle < limits[0][0] or servo_1_angle > limits[0][1]:
                self.get_logger().error(f"Servo 1 (leg id: {leg.leg_id}) cannot reach anlge {servo_1_angle}")
                return None

            if servo_2_angle < limits[1][0] or servo_2_angle > limits[1][1]:
                self.get_logger().error(f"Servo 2 (leg id: {leg.leg_id}) cannot reach anlge {servo_1_angle}")
                return None

            if servo_3_angle < limits[2][0] or servo_3_angle > limits[2][1]:
                self.get_logger().error(f"Servo 3 (leg id: {leg.leg_id}) cannot reach anlge {servo_1_angle}")
                return None

            servo_angles = ServoAngles()
            servo_angles.header.stamp = self.get_clock().now()
            servo_angles.leg_id = leg.leg_id

            servo_angles.hip_servo_angle = servo_1_angle
            servo_angles.thigh_servo_angle = servo_2_angle
            servo_angles.calf_servo_angle = servo_3_angle

            servo_angle_list.servo_angles_list.append(servo_angles)

        return servo_angle_list
            

    def convert_to_hip_frame(self, fp: FootPosition):
        x = fp.foot_position.x
        y = self.hip_hight - fp.foot_position.y
        z = fp.foot_position.z
        return FootPos(x=x, y=y, z=z)

    def publish_leg_angles(self, leg_angle_list: LegAnglesSet):
        self.leg_angle_publisher.publish(leg_angle_list)

    def publish_servo_angles(self, servo_angle_list: ServoAnglesSet):
        self.servo_angle_publisher.publish(servo_angle_list)

def main():
    rclpy.init()
    ik_node = InverseKinematicsNode()

    rclpy.spin(ik_node)

    ik_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()