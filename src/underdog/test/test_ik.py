from multiprocessing.managers import ValueProxy
from traceback import print_exc
from typing import NamedTuple

from ament_index_python import get_package_share_directory
from numpy import deg2rad, rad2deg
from pytest import approx
import yaml
import matplotlib.pyplot as plt
import numpy as np

from underdog.ik_helper import JointLimits, KinematicsHelper, FootPos, LegState, IKSolverError
from underdog_interfaces.msg._leg_angles import LegAngles
from underdog_interfaces.msg._servo_angles import ServoAngles



class FootPosition(NamedTuple):
    foot_position: FootPos
    leg_id: int
    
class test_fuzzing:
    def init(self):
        share_dir = get_package_share_directory('underdog')
        path = share_dir + '/config/ik_config.yaml'
        path_mech = share_dir + '/config/mechanical_config.yaml'

        with open(path, "r", encoding="utf-8") as file:
            config = yaml.safe_load(file)

        with open(path_mech, "r", encoding="utf-8") as file:
            config_mech = yaml.safe_load(file)

        gait_lim = config_mech["gait_limits"]

        self.L1 = config["L1"]
        L2 = config["L2"]
        L3 = config["L3"]
        self.L4 = config["L4"]
        tol = config["solve_tol"]
        limits = JointLimits(*deg2rad(config["limits"]))
        self.ik_helper = KinematicsHelper(self.L1, L2, L3, self.L4, tol, limits)

        self.hip_height = config["hip_height"]

        self.x_min=-gait_lim[0]
        self.x_max=gait_lim[0]
        self.y_min=-gait_lim[1]
        self.y_max=gait_lim[2]
        self.z_min=-0.05
        self.z_max=gait_lim[-1]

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


    def convert_to_hip_frame(self, fp: FootPosition):
        x = fp.foot_position.x+self.L1
        y = self.hip_height - fp.foot_position.y
        z = fp.foot_position.z + self.L4
        return FootPos(x=x, y=y, z=z)

    def print_angles(self, state: LegState):
        print(f"t1: {rad2deg(state.theta_1)}, t2: {rad2deg(state.theta_2)}, t3: {rad2deg(state.theta_3)}")

    def get_all_corners(self):
        return [
            (self.x_min, self.y_min, self.z_min),
            (self.x_max, self.y_min, self.z_min),
            (self.x_min, self.y_max, self.z_min),
            (self.x_max, self.y_max, self.z_min),
            (self.x_min, self.y_min, self.z_max),
            (self.x_max, self.y_min, self.z_max),
            (self.x_min, self.y_max, self.z_max),
            (self.x_max, self.y_max, self.z_max),
        ]

    def verify_servo_angles(self, leg: LegAngles):
        centers = self.servo_centers[leg.leg_id]
        limits = self.servo_limits[leg.leg_id]
        offsets = self.servo_offsets[leg.leg_id]
        directions = self.servo_directions[leg.leg_id]
        equiv_theta_1 = rad2deg(leg.theta_1)
        equiv_theta_2 = rad2deg(leg.theta_2)
        equiv_theta_3 = rad2deg(leg.theta_3) + equiv_theta_2 + 0

        servo_1_angle = equiv_theta_1 * directions[0] + centers[0] + offsets[0]
        servo_2_angle = equiv_theta_2 * directions[1] + centers[1] + offsets[1]
        servo_3_angle = equiv_theta_3 * directions[2] + centers[2] + offsets[2]

        if servo_1_angle < limits[0][0] or servo_1_angle > limits[0][1]:
            print(f"Servo 1 (leg id: {leg.leg_id}) cannot reach anlge {servo_1_angle}")
            raise ValueError

        if servo_2_angle < limits[1][0] or servo_2_angle > limits[1][1]:
            print(f"Servo 2 (leg id: {leg.leg_id}) cannot reach anlge {servo_2_angle}")
            raise ValueError

        if servo_3_angle < limits[2][0] or servo_3_angle > limits[2][1]:
            print(f"Servo 3 (leg id: {leg.leg_id}) cannot reach anlge {servo_3_angle}")
            raise ValueError

    def test_corners(self):
        self.init()
        for id in [1, 2, 3, 4]:
            for corner in self.get_all_corners():
                print(f"Leg {id} to {corner}")
                fp_g = FootPosition(leg_id=id, foot_position=FootPos(*corner))
                fp_hip = self.convert_to_hip_frame(fp_g)
                print(f"as foot relative {fp_hip}")
                angles = self.ik_helper.inverse_kinematics(fp_hip)
                test = self.ik_helper.forward_kinematics(angles)
                assert(test == approx(fp_hip))
                print("Passed")
        print("All passed")

    def test_fuzz(self):
        self.init()
        n = 5000
        good_points = [[],[],[]]
        bad_points = [[],[],[]]
        id=1
        print(f"testing leg: {id}")
        rng = np.random.default_rng()
        x_in = rng.uniform(low=self.x_min*3, high=self.x_max*3, size=n)
        y_in = rng.uniform(low=self.y_min*3, high=self.y_max*3, size=n)
        z_in = rng.uniform(low=self.z_min*3, high=self.z_max*3, size=n)
        for i in range(n):
            fp_g = FootPosition(leg_id=id, foot_position=FootPos(x_in[i], y_in[i], z_in[i]))
            fp_hip = self.convert_to_hip_frame(fp_g)
            angles = None
            try:
                angles = self.ik_helper.inverse_kinematics(fp_hip)
                test = self.ik_helper.forward_kinematics(angles)
                assert(test == approx(fp_hip))
                leg_ang = LegAngles(leg_id = id, theta_1=angles.theta_1, theta_2=angles.theta_2, theta_3=angles.theta_3)
                self.verify_servo_angles(leg_ang)
                good_points[0].append(x_in[i])
                good_points[1].append(y_in[i])
                good_points[2].append(z_in[i])
            except (IKSolverError,  ValueError, AssertionError):
                # print(f"FAILED: leg: {id} on position {fp_hip}")  
                bad_points[0].append(x_in[i])
                bad_points[1].append(y_in[i])
                bad_points[2].append(z_in[i])

        print("plotting")
        fig = plt.figure()  
        ax = fig.add_subplot(111, projection="3d")

        corners = self.get_all_corners()
        c_x, c_y, c_z, = map(list, zip(*corners))

        scatter2 = ax.scatter(good_points[0], good_points[1], good_points[2], c='tab:green', alpha = 1) # type: ignore

        scatter3 = ax.scatter(bad_points[0], bad_points[1], bad_points[2], c='tab:red', alpha=0) # type: ignore

        scatter1 = ax.scatter(c_x, c_y, c_z, c='tab:blue', alpha=1, s=40) # type: ignore

        ax.set_xlabel("X Axis")
        ax.set_ylabel("Y Axis")
        ax.set_zlabel("Z Axis")
        plt.show()



if __name__ =="__main__":
    t = test_fuzzing()
    t.test_fuzz()