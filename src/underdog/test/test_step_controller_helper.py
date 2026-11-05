""" Test step_controller_helper.py """

import yaml
from underdog.step_controller_helper import StepControllerHelper
import pytest
import matplotlib.pyplot as plt

class TestStepControllerHelper():
    """
    Test step_controller_helper.py
    """
    def create_helper(self):
        """
        Initialize a StepControllerHelper
        """
        with open("src/underdog/config/config.yaml", "r", encoding="utf-8") as file:
            config = yaml.safe_load(file)
        self.helper = StepControllerHelper(
            config["t_scale"], config["path"], config["acceleration"], config["offsets"]
        )

    def test_graph_time_warp(self):
        """
        Plot the bezier progress over time.
        """
        dt = 0.04
        plt.figure()
        self.create_helper()
        for i in range(100):
            plt.plot(i * dt, self.helper.get_progress(i * dt, 0), "*")

        plt.show()

    def test_graph_walking_straight(self):
        """
        Plot the foot position over time.
        """
        dt = 0.02
        plt.figure()
        self.create_helper()
        self.helper.set_target_vel(1, 0, 0)
        for i in range(100):
            self.helper.increment_velocity(dt)
            t = self.helper.get_progress(i * dt, 0)
            pos, _, _, _ = self.helper.trot(t)
            plt.plot(pos.x, pos.z, "*")

        plt.show()

#TestStepControllerHelper().test_graph_time_warp()
TestStepControllerHelper().test_graph_walking_straight()
