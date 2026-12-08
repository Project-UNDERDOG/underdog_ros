from typing import List

from ament_index_python import get_package_share_directory
from numpy import deg2rad, rad2deg
import rclpy
from rclpy.node import Node
import yaml

from underdog.ik_helper import JointLimits, KinematicsHelper, IKSolverError, FootPos
from underdog_interfaces.msg import FootPositionSet, FootPosition, ServoAngles, ServoAnglesSet, LegAngles, LegAnglesSet
from geometry_msgs.msg import Point



class CalibrationNode(Node):
    def __init__(self, config: dict):
        super().__init__("calibration_node")

        # TODO: set qos profile

        self.servo_angle_publisher = self.create_publisher(ServoAnglesSet, "servo_angles_set", 10)
        self.leg_angle_publisher = self.create_publisher(LegAnglesSet, "leg_angles_set", 10)

        print(config)

        self.L1 = config["L1"]
        self.L2 = config["L2"]
        self.L3 = config["L3"]
        self.L4 = config["L4"]
        tol = config["solve_tol"]
        limits = JointLimits(*deg2rad(config["limits"]))
        self.ik_helper = KinematicsHelper(self.L1, self.L2, self.L3, self.L4, tol, limits)

        self.hip_height = config["hip_height"]

        self.servo_centers = {
            ServoAngles.FRONT_LEFT: config["servo_centers"]["FL"], 
            ServoAngles.BACK_LEFT: config["servo_centers"]["BL"],
            ServoAngles.BACK_RIGHT: config["servo_centers"]["BR"],
            ServoAngles.FRONT_RIGHT: config["servo_centers"]["FR"]
            }

        self.servo_limits = {
            ServoAngles.FRONT_LEFT: config["servo_limits"]["FL"], 
            ServoAngles.BACK_LEFT: config["servo_limits"]["BL"], 
            ServoAngles.BACK_RIGHT: config["servo_limits"]["BR"], 
            ServoAngles.FRONT_RIGHT: config["servo_limits"]["FR"]
        }

        self.servo_offsets = {
            ServoAngles.FRONT_LEFT: config["servo_offsets"]["FL"], 
            ServoAngles.BACK_LEFT: config["servo_offsets"]["BL"], 
            ServoAngles.BACK_RIGHT: config["servo_offsets"]["BR"], 
            ServoAngles.FRONT_RIGHT: config["servo_offsets"]["FR"]
        }

        self.servo_directions = {
            ServoAngles.FRONT_LEFT: config["servo_directions"]["FL"], 
            ServoAngles.BACK_LEFT: config["servo_directions"]["BL"], 
            ServoAngles.BACK_RIGHT: config["servo_directions"]["BR"], 
            ServoAngles.FRONT_RIGHT: config["servo_directions"]["FR"] 
        }


        fl_p = FootPos(x=0, y=0, z=0)
        bl_p = FootPos(x=0, y=0, z=0)
        br_p = FootPos(x=0, y=0, z=0)
        fr_p = FootPos(x=0, y=0, z=0)
        fl_a = self.ik_helper.inverse_kinematics(fl_p)
        bl_a = self.ik_helper.inverse_kinematics(bl_p)
        br_a = self.ik_helper.inverse_kinematics(br_p)
        fr_a = self.ik_helper.inverse_kinematics(fr_p)
        fl = LegAngles(leg_id=LegAngles.FRONT_LEFT, theta_1=fl_a.theta_1, theta_2=fl_a.theta_2, theta_3=fl_a.theta_3)          
        bl = LegAngles(leg_id=LegAngles.BACK_LEFT, theta_1=bl_a.theta_1, theta_2=bl_a.theta_2, theta_3=bl_a.theta_3)  
        br = LegAngles(leg_id=LegAngles.BACK_RIGHT, theta_1=br_a.theta_1, theta_2=br_a.theta_2, theta_3=br_a.theta_3) 
        fr = LegAngles(leg_id=LegAngles.FRONT_RIGHT, theta_1=fr_a.theta_1, theta_2=fr_a.theta_2, theta_3=fr_a.theta_3)

        # fl = LegAngles(leg_id=LegAngles.FRONT_LEFT, theta_1=deg2rad(0), theta_2=deg2rad(-50), theta_3=0)
        # bl = LegAngles(leg_id=LegAngles.BACK_LEFT, theta_1=deg2rad(0), theta_2=deg2rad(-50), theta_3=deg2rad(0))
        # br = LegAngles(leg_id=LegAngles.BACK_RIGHT, theta_1=deg2rad(0), theta_2=deg2rad(-50), theta_3=deg2rad(0))
        # fr = LegAngles(leg_id=LegAngles.FRONT_RIGHT, theta_1=deg2rad(0), theta_2=deg2rad(-50), theta_3=deg2rad(0))
        set = LegAnglesSet(leg_angles_list=[fl, bl, br, fr])

        servo_set = self.convert_to_servo(set)
        
        # fl = ServoAngles(leg_id=ServoAngles.FRONT_LEFT, hip_servo_angle=89.0, thigh_servo_angle=3.0, calf_servo_angle=0.0)
        # bl = ServoAngles(leg_id=ServoAngles.BACK_LEFT, hip_servo_angle=93.0, thigh_servo_angle=18.0, calf_servo_angle=7.0)
        # br = ServoAngles(leg_id=ServoAngles.BACK_RIGHT, hip_servo_angle=97.0, thigh_servo_angle=163.0, calf_servo_angle=180.0)
        # fr = ServoAngles(leg_id=ServoAngles.FRONT_RIGHT, hip_servo_angle=99.0, thigh_servo_angle=174.0, calf_servo_angle=180.0)

        # servo_set = ServoAnglesSet(servo_angles_list=[fl, bl, br, fr])
        if servo_set != None:
            self.publish_servo_angles(servo_set)

    def calculate_leg_angles(self, msg: FootPositionSet):
        leg_angles_set = LegAnglesSet()
        for foot in msg.foot_position_list:
            foot_pos = self.convert_to_hip_frame(foot)
            if foot.leg_id == 3: 
                print(foot_pos)
            # print(f"ID: {foot.leg_id} trying to solve {foot_pos}")
            try:
                angles = self.ik_helper.inverse_kinematics(foot_pos)
            except IKSolverError:
                self.get_logger().error(f"Could not solve IK for leg ID: {foot.leg_id}")
                return None

            leg_angle = LegAngles()
            leg_angle.header.stamp = foot.header.stamp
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
            offsets = self.servo_offsets[leg.leg_id]
            directions = self.servo_directions[leg.leg_id]
            equiv_theta_1 = rad2deg(leg.theta_1)
            equiv_theta_2 = rad2deg(leg.theta_2)
            equiv_theta_3 = rad2deg(leg.theta_3) + equiv_theta_2 + 0

            print(directions)
            servo_1_angle = equiv_theta_1 * directions[0] + centers[0] + offsets[0]
            servo_2_angle = equiv_theta_2 * directions[1] + centers[1] + offsets[1]
            servo_3_angle = equiv_theta_3 * directions[2] + centers[2] + offsets[2]
            print(f"{equiv_theta_3=} + {directions[2]=} + {centers[2]=} + {offsets[2]=}")
            print(f"Leg {leg.leg_id} to {servo_1_angle}, {servo_2_angle}, {servo_3_angle}")

            if servo_1_angle < limits[0][0] or servo_1_angle > limits[0][1]:
                self.get_logger().error(f"Servo 1 (leg id: {leg.leg_id}) cannot reach anlge {servo_1_angle}")
                return None

            if servo_2_angle < limits[1][0] or servo_2_angle > limits[1][1]:
                self.get_logger().error(f"Servo 2 (leg id: {leg.leg_id}) cannot reach anlge {servo_2_angle}")
                return None

            if servo_3_angle < limits[2][0] or servo_3_angle > limits[2][1]:
                self.get_logger().error(f"Servo 3 (leg id: {leg.leg_id}) cannot reach anlge {servo_3_angle}")
                return None

            servo_angles = ServoAngles()
            servo_angles.header.stamp = leg.header.stamp
            servo_angles.leg_id = leg.leg_id

            servo_angles.hip_servo_angle = servo_1_angle
            servo_angles.thigh_servo_angle = servo_2_angle
            servo_angles.calf_servo_angle = servo_3_angle

            servo_angle_list.servo_angles_list.append(servo_angles)

        return servo_angle_list
            

    def convert_to_hip_frame(self, fp: FootPosition):
        x = fp.foot_position.x+self.L1
        y = self.hip_height - fp.foot_position.z
        z = -fp.foot_position.y + self.L4
        return FootPos(x=x, y=y, z=z)

    def publish_leg_angles(self, leg_angle_list: LegAnglesSet):
        self.leg_angle_publisher.publish(leg_angle_list)

    def publish_servo_angles(self, servo_angle_list: ServoAnglesSet):
        self.servo_angle_publisher.publish(servo_angle_list)
        leg = servo_angle_list.servo_angles_list[0]
        leg_id = leg.leg_id;
        # self.get_logger().info(f"Leg {leg_id}, driven to hip: {leg.hip_servo_angle}, thigh: {leg.thigh_servo_angle}, calf: {leg.calf_servo_angle}")

def main():

    share_dir = get_package_share_directory('underdog')
    path = share_dir + '/config/ik_config.yaml'

    with open(path, "r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    rclpy.init()

    ik_node = CalibrationNode(config)

    rclpy.spin(ik_node)

    ik_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
