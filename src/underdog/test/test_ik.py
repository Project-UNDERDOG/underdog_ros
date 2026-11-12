from turtle import forward
from typing import NamedTuple

from ament_index_python import get_package_share_directory
from numpy import deg2rad, rad2deg
import yaml

from underdog.ik_helper import JointLimits, KinematicsHelper, FootPos, LegState
from underdog_interfaces.msg._servo_angles import ServoAngles


share_dir = get_package_share_directory('underdog')
path = share_dir + '/config/ik_config.yaml'

with open(path, "r", encoding="utf-8") as file:
    config = yaml.safe_load(file)

L1 = config["L1"]
L2 = config["L2"]
L3 = config["L3"]
L4 = config["L4"]
tol = config["solve_tol"]
limits = JointLimits(*deg2rad(config["limits"]))
ik_helper = KinematicsHelper(L1, L2, L3, L4, tol, limits)

hip_height = config["hip_height"]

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



class FootPosition(NamedTuple):
    foot_position: FootPos
    leg_id: int
    
def convert_to_hip_frame(fp: FootPosition):
    is_left = fp.leg_id < 2
    x = fp.foot_position.x+L1
    y = hip_height - fp.foot_position.y
    z = fp.foot_position.z + L4 * (-1 if is_left else 1)
    return FootPos(x=x, y=y, z=z)

def print_angles(state: LegState):
    print(f"t1: {rad2deg(state.theta_1)}, t2: {rad2deg(state.theta_2)}, t3: {rad2deg(state.theta_3)}")


test_point = FootPosition(foot_position=FootPos(0, 0, 0), leg_id=0)
# hip_frame = convert_to_hip_frame(test_point);
hip_frame = FootPos(x=0.024692785712742894, y=0.20625053764311235, z=0.094)

print(hip_frame)

angles = ik_helper.inverse_kinematics(hip_frame)
print_angles(angles)
test = ik_helper.forward_kinematics(angles)
print(test)
