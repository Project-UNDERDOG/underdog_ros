from math import acos, asin, atan, cos, sin, sqrt, pi
from typing import List, NamedTuple

from cv2 import LINE_4
import fontTools

class LegState(NamedTuple):
    theta_1: float
    theta_2: float
    theta_3: float

class FootPos(NamedTuple):
    x: float
    y: float
    z: float

class JointLimits(NamedTuple):
    theta_1_min: float
    theta_1_max: float
    theta_2_min: float
    theta_2_max: float
    theta_3_min: float
    theta_3_max: float

class IKSolverError(Exception):
    """Exception raised when an Inverse Kinematics solver fails."""
    def __init__(self, message="IK program could not find a valid solution."):
        self.message = message
        super().__init__(self.message)

class KinematicsHelper:
    def __init__(self, L1: float, L2: float, L3: float, L4: float, ik_tolerance: float, limits: JointLimits):
        self.L1 = L1
        self.L2 = L2
        self.L3 = L3
        self.L4 = L4

        self.ik_tolerance = ik_tolerance

        self.theta_1_min = limits.theta_1_min
        self.theta_1_max = limits.theta_1_max
        self.theta_2_min = limits.theta_2_min
        self.theta_2_max = limits.theta_2_max
        self.theta_3_min = limits.theta_3_min
        self.theta_3_max = limits.theta_3_max

    def forward_kinematics(self, state: LegState):
        t1 = state.theta_1
        t2 = state.theta_2
        t3 = state.theta_3
        phi = t2+t3

        z = -self.L2*sin(t1)*cos(t2) + self.L3*sin(t1)*sin(phi) + self.L4*cos(t1)
        y = self.L2*cos(t1)*cos(t2) - self.L3*cos(t1)*sin(phi) + self.L4*sin(t1)
        x = self.L1+self.L2*sin(t2) + self.L3*cos(phi)

        pose = FootPos(x, y, z)

        return pose

    def inverse_kinematics(self, point: FootPos):
        x = point.x
        y = point.y
        z = point.z

        possible_t1: List[float] = []
        t1_i: int = 0
        possible_t2_p: List[float] = []
        possible_t2_n: List[float] = []
        t2_p_i: int = 0
        t2_n_i: int = 0
        t3_p: float = 0
        t3_n: float = 0
        t3_p_exist: bool = False
        t3_n_exist: bool = False

        # Find theta_1
        phi = atan(y / z)
        R = sqrt(z**2+y**2)
        alpha = acos(self.L4 / R)

        for k in range(-1, 2):
            potential_t1_p = phi + alpha + k*pi
            potential_t1_n = phi - alpha + k*pi
            t = potential_t1_p
            if t > self.theta_1_min and t < self.theta_1_max:
                possible_t1[t1_i] = t
                t1_i += 1
            
            t = potential_t1_n
            if t > self.theta_1_min and t < self.theta_1_max:
                possible_t1[t1_i] = t
                t1_i += 1
        

        # Find theta_3
        t3 = asin(((self.L2**2)+(self.L3**2)+(self.L4**2)-(z**2)-(y**2)-(x-self.L1)**2) / (2*self.L2*self.L3))
        if t3 < self.theta_3_max and t3 > self.theta_3_min:
            t3_p = t3
            t3_p_exist = True
        
        if -t3 < self.theta_3_max and -t3 > self.theta_3_min:
            t3_n = -t3
            t3_n_exist = True
        
        
        # Find theta_2
        if t3_p_exist:
            A = self.L3*cos(t3_p)
            B = self.L2 - self.L3*sin(t3_p)
            S = sqrt((A**2)+(B**2))
            psi = atan(B / A)
            beta = acos((x-self.L1)/S)

            for k in range(-1, 2):
                potential_t2_p = psi + beta + k*pi
                potential_t2_n = psi - beta + k*pi
                t = potential_t2_p

                if t > self.theta_2_min and t < self.theta_2_max:
                    possible_t2_p[t2_p_i] = t
                    t2_p_i += 1
                
                t = potential_t2_n

                if t > self.theta_2_min and t < self.theta_2_max:
                    possible_t2_p[t2_p_i] = t
                    t2_p_i += 1     
        

        if t3_n_exist: 
            A = self.L3*cos(t3_n)
            B = self.L2 - self.L3*sin(t3_n)
            S = sqrt((A**2)+(B**2))
            psi = atan(B / A)
            beta = acos((x-self.L1)/S)

            t2: float = 0
            for k in range(-1, 2):
                potential_t2_p = psi + beta + k*pi
                potential_t2_n = psi - beta + k*pi
                t = potential_t2_p

                if t > self.theta_2_min and t < self.theta_2_max:
                    possible_t2_n[t2_n_i] = t
                    t2_n_i += 1
                
                t = potential_t2_n

                if t > self.theta_2_min and t < self.theta_2_max:
                    possible_t2_n[t2_n_i] = t
                    t2_n_i += 1
                

        for k1 in range(0, t1_i): 
            t1 = possible_t1[k1]
            if t3_p_exist: 
                t3 = t3_p 
                for k2 in range(0, t2_p_i): 
                    t2 = possible_t2_p[k2]
                    test_state = LegState(theta_1 = t1, theta_2  = t2, theta_3= t3)
                    res_point = self.forward_kinematics(test_state)

                    if self.approxEqual(point, res_point):
                        return test_state
                    
                
            if t3_n_exist:
                t3 = t3_n 
                for k2 in range(0, t2_n_i): 
                    t2 = possible_t2_n[k2]
                    test_state = LegState(theta_1=t1, theta_2=t2, theta_3=t3)
                    res_point = self.forward_kinematics(test_state) 
                    if self.approxEqual(point, res_point):
                        return test_state
        
        raise IKSolverError


    def approxEqual(self, a: FootPos, b: FootPos):
        tolerance = self.ik_tolerance
        x_diff = abs(a.x - b.x);
        x_eq = (x_diff < tolerance);
        y_diff = abs(a.y - b.y);
        y_eq = (y_diff < tolerance);
        z_diff = abs(a.z - b.z);
        z_eq = (z_diff < tolerance);
        return x_eq and y_eq and z_eq;
    