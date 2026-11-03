"""
Provide the logic for the step controller Node.
"""

import math

class StepControllerHelper():
    """
    Attributes:
        x_scale (float): The amount the foot path is scaled in the x direction.
        y_scale (float): The amount the foot path is scaled in the y direction.
        z_scale (float): The amount the foot path is scaled in the z direction.
        t_scale (float): The amount the speed of the foot path is scaled by.

        path (tuple[3]<tuple[4]<tuple[2]>>):
            The x=y and z coordinates of the three cubic bezier curves,
            in meters, that represent the path each foot traces out
            if the scaling attributes are all one.
    """
    def __init__(self, t_scale, path):
        """
        Initialize the attributes.

        Args:
            t_scale (float): The amount the speed of the foot path is scaled by.

            path (tuple[3]<tuple[4]<tuple[2]>>):
                The x=y and z coordinates of the three cubic bezier curves,
                in meters, that represent the path each foot traces out
                if the scaling attributes are all one.
        """
        # Initialize the scaling attributes.
        self.x_scale = 0.0
        self.y_scale = 0.0
        self.z_scale = 0.0
        self.t_scale = t_scale

        # Initialize the unscaled foot path.
        self.path = path

    def bezier_progress(self, time):
        """
        Loop and warp time so it can be used to progress
        along a spline defined by three bezier curves.

        Args:
            time (float): The current time in seconds.
        
        Returns:
            A float in the range [0, 3) representing how far along
            the spline the current foot position should be,
            where [0, 1) is on the first bezier curve,
            [1, 2) is on the second, and [2, 3) is on the third.
        """
        # Scale time with self.t_scale
        scaled_time = time * self.t_scale

        # Loop the time to the range [0, 2)
        mod_time = scaled_time % 2
        assert 0 <= mod_time < 2

        # When mod_time is in the range [1, 2):
        if 1 <= mod_time < 2:
            # Warp time so it goes faster when mod_time is closer to 0.5.
            return 2*mod_time - math.sin(2*math.pi*mod_time) * 0.5/math.pi

        # When mod_time is in the range [0, 1),
        # warp time linearly but make it continuous at mod_time = 1.
        return mod_time + 1

    def interpolate_on_path(self, t):
        """
        Find the point on the foot path spline that
        corresponds to the current progress along it.

        Args:
            t (float): in the range [0, 3) representing how far along
            the spline the current foot position should be,
            where [0, 1) is on the first bezier curve,
            [1, 2) is on the second, and [2, 3) is on the third.
        
        Returns:
            point (tuple[3]<float>): The x, y, & z coordinates of the
            current point on the foot path in meters.
        """
        # Decompose t into the index of a bezier curve and progress on it.
        index = int(t)
        t = t - index
        nt = 1 - t # Negative t, goes from 1 to 0 with time instead of 0 to 1.
        b = self.path[index] # The bezier curve.

        # Find the x=y and z on that bezier curve at t
        xy = b[0][0]*nt*nt*nt + b[1][0]*3*nt*nt*t + b[2][0]*3*nt*t*t + b[3][0]*t*t*t
        z = b[0][1]*nt*nt*nt + b[1][1]*3*nt*nt*t + b[2][1]*3*nt*t*t + b[3][1]*t*t*t

        # Scale x, y, & z with their scaling attributes.
        x_scaled = xy * self.x_scale
        y_scaled = xy * self.y_scale
        z_scaled = z * self.z_scale

        # Return a tuple of x, y, & z
        return (x_scaled, y_scaled, z_scaled)
