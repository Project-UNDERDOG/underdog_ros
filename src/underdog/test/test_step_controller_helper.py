""" Test step_controller_helper.py """

import yaml
from underdog.step_controller_helper import StepControllerHelper
import pytest
import matplotlib.pyplot as plt
from ament_index_python.packages import get_package_share_directory

class TestStepControllerHelper():
    """
    Test step_controller_helper.py
    """
    def create_helper(self):
        """
        Initialize a StepControllerHelper
        """
        share_dir = get_package_share_directory('underdog')
        gait_path = share_dir + '/config/gait_config.yaml'
        mechanical_path = share_dir + '/config/mechanical_config.yaml'

        with open(gait_path, "r", encoding="utf-8") as file:
            gait_params = yaml.safe_load(file)

        with open(mechanical_path, "r", encoding="utf-8") as file:
            physical_constants = yaml.safe_load(file)

        self.helper = StepControllerHelper(
            gait_params["t_scale"], gait_params["path"], gait_params["acceleration"],
            physical_constants["cor_offsets"], physical_constants["gait_limits"],
            gait_params["gait_size"], gait_params["balance_offset"]
        )

    def test_graph_time_warp(self):
        """
        Plot the bezier progress over time.
        """
        dt = 0.04
        points = 100
        plt.figure()
        self.create_helper()
        for i in range(points):
            plt.plot(i * dt, self.helper.get_crawl_progress(i * dt, 0), "*")

        plt.show()

    def test_graph_walking_straight(self):
        """
        Plot the foot position over time.
        """
        dt = 0.01
        points = 1000
        self.create_helper()
        self.helper.set_target_vel(1, 0, 0)
        xs = []
        zs = []
        for i in range(points):
            self.helper.increment_velocity(dt)
            pos, _, _, _ = self.helper.trot(i * dt)
            xs.append(pos.x)
            zs.append(pos.z)

        plt.figure()
        plt.plot(xs, zs)
        plt.plot(xs[::7], zs[::7], '*')
        plt.axis("equal")
        plt.title(f"Accelerate from stationary to max velocity over {dt * points} seconds")
        plt.xlabel("foot position, forward (meters)")
        plt.ylabel("foot position, up (meters)")
        plt.show()

    def test_graph_xz_vs_t(self):
        """
        Plot the foot position over time.
        """
        dt = 0.01
        points = 1000
        self.create_helper()
        self.helper.set_target_vel(0.5, 0, 0)
        ts = []
        xs = []
        zs = []
        for i in range(points):
            self.helper.increment_velocity(dt)
            pos, _, _, _ = self.helper.trot(i * dt)
            ts.append(i * dt)
            xs.append(pos.x)
            zs.append(pos.z)

        plt.figure()
        plt.plot(ts, xs)
        plt.plot(ts, zs)
        plt.show()

TestStepControllerHelper().test_graph_time_warp()
#TestStepControllerHelper().test_graph_walking_straight()
#TestStepControllerHelper().test_graph_xz_vs_t()
