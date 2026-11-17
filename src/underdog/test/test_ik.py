from typing import NamedTuple

from ament_index_python import get_package_share_directory
from numpy import deg2rad, rad2deg
from pytest import approx
import yaml
import matplotlib.pyplot as plt
import numpy as np

from underdog.ik_helper import JointLimits, KinematicsHelper, FootPos, LegState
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
        self.y_min=0
        self.y_max=gait_lim[2]
        self.z_min=-gait_lim[1]
        self.z_max=gait_lim[1]

        servo_centers = {
            ServoAngles.FRONT_LEFT: config["servo_centers"]["FL"], 
            ServoAngles.BACK_LEFT: config["servo_centers"]["BL"],
            ServoAngles.BACK_RIGHT: config["servo_centers"]["BR"],
            ServoAngles.FRONT_RIGHT: config["servo_centers"]["FR"]
            }

        servo_limits = {
            ServoAngles.FRONT_LEFT: config["servo_limits"]["FL"], 
            ServoAngles.BACK_LEFT: config["servo_limits"]["BL"], 
            ServoAngles.BACK_RIGHT: config["servo_limits"]["BR"], 
            ServoAngles.FRONT_RIGHT: config["servo_limits"]["FR"]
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
        n = 1000
        for id in [1, 2, 3, 4]:
            rng = np.random.default_rng()
            x_in = rng.uniform(low=self.x_min, high=self.x_max, size=n)
            y_in = rng.uniform(low=self.y_min, high=self.y_max, size=n)
            z_in = rng.uniform(low=self.z_min, high=self.z_max, size=n)
            for i in range(n):
                fp_g = FootPosition(leg_id=id, foot_position=FootPos(x_in[i], y_in[i], z_in[i]))
                fp_hip = self.convert_to_hip_frame(fp_g)
                angles = self.ik_helper.inverse_kinematics(fp_hip)
                test = self.ik_helper.forward_kinematics(angles)
                try:
                    assert(test == approx(fp_hip))
                except:
                    print(f"FAILED: leg: {id} on position {fp_hip}")                



if __name__ =="__main__":
    t = test_fuzzing()
    t.test_fuzz()