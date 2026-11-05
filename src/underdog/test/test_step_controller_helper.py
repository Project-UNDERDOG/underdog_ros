""" Test step_controller_helper.py """

import yaml
from underdog.step_controller_helper import StepControllerHelper

class TestStepControllerHelper():
    """
    Test step_controller_helper.py
    """
    def create_helper(self):
        """
        Initialize a StepControllerHelper
        """
        with open("underdog/config/config.yaml", "r", encoding="utf-8") as file:
            config = yaml.safe_load(file)
        self.helper = StepControllerHelper(
            config["t_scale"], config["path"], config["acceleration"], config["offsets"]
        )

    def test_

