"""
Provide the logic for the step controller Node.
"""

import math
from collections import namedtuple
from geometry_msgs.msg import Point

class StepControllerHelper():
    """
    Attributes:
        _t_scale (float): The amount the speed of the foot path is scaled by.
        feet (QuadFootSet<FootState>): The state of each foot.
        _path (list[3]<list[4]<list[2]<float>>>):
            The x=y and z coordinates of the three cubic bezier curves,
            in meters, that represent the path each foot traces out
            if the scaling attributes are all one.
        _acceleration (float): The speed at which scalars can be changed by
            measured in meters per second per second.
        _x_balance_offset: The displacement in the x direction from each hip
            to the center of oscillation of each foot in meters.
        _y_balance_offset: The displacement in the y direction from each hip
            to the center of oscillation of each foot in meters.
        _body_pitch (float): The angle of the body in the y direction
            where 0 is facing forward, positive is head tilted down
            and negative is head tilted up, measured in radians.
        target_pitch (float): The target value for body pitch.
        _max_body_pitch (float): The maximum absolute value of body pitch.
        _body_roll (float): The angle of the body in the x direction
            where 0 is straight, positive is right tilted down
            and negative is right tilted up, measured in radians.
        target_roll (float): The target value for body roll.
        _max_body_roll (float): The maximum absolute value of body roll.
        _body_angle_velocity (float): The speed at which the body roll
            can be changed by, measured in radians per second.
        _prance_height (float): The amount added to _z_scale after calculating it from x & y scale.
        target_prance_height (float): The target value for _prance_height.
        _stoop_height (float): The amount the z value is increased on each foot before publishing.
        target_stoop_height (float): The target value for _stoop_height.
        _cor_height (float): The height of the center of rotation of the robot in meters.
        _step_height_scale (float): The ratio of the height of the step animation
            to half of the step length.
    """
    QuadFootSet = namedtuple("QuadFootSet", ["fl", "bl", "br", "fr"])

    def __init__(self, config):
        """
        Initialize the attributes.

        Args:
            config (dict): The parameters for the helper.
        """
        scale_limits = (
            config["gait_limits"][0] / config["gait_size"][0],
            config["gait_limits"][1] / config["gait_size"][0],
            config["gait_limits"][2] / config["gait_size"][1]
        )
        self._t_scale = config["t_scale"]
        self.feet = self.QuadFootSet(
            FootState(config["cor_offsets"][0], scale_limits),
            FootState(config["cor_offsets"][1], scale_limits),
            FootState(config["cor_offsets"][2], scale_limits),
            FootState(config["cor_offsets"][3], scale_limits)
        )
        self._path = config["path"]
        self._acceleration = config["acceleration"]
        self._x_balance_offset = config["x_balance_offset"]
        self._y_balance_offset = config["y_balance_offset"]
        self.target_pitch = 0
        self._body_pitch = 0
        self._max_body_pitch = config["max_body_pitch"]
        self.target_roll = 0
        self._body_roll = 0
        self._max_body_roll = config["max_body_roll"]
        self._body_angle_velocity = config["body_angle_velocity"]
        self._prance_height = 0.0
        self.target_prance_height = 0.0
        self._stoop_height = 0.0
        self.target_stoop_height = 0.0
        self._cor_height = config["hip_height"]
        self._step_height_scale = config["step_height_scale"]

    def get_trot_progress(self, time, offset):
        """
        Loop and warp time so it can be used to progress
        along a spline defined by three bezier curves.
        Equal time is allocated to the first two bezier
        curves as there is to the third.

        Args:
            time (float): The current time in seconds.
            offset (float): The amount to offset the step by in time,
            1 for the step/stride time, 0.5 for half of it, etc.
        
        Returns:
            A float in the range [0, 3) representing how far along
            the spline the current foot position should be,
            where [0, 1) is on the first bezier curve,
            [1, 2) is on the second, and [2, 3) is on the third.
        """
        # Scale time with self._t_scale
        scaled_time = time * self._t_scale

        # Offset time
        offset_time = scaled_time + offset

        # Loop the time to the range [0, 1)
        mod_time = offset_time % 1
        assert 0 <= mod_time < 1

        # When mod_time is in the range [0, 1):
        if 0 <= mod_time < 0.5:
            # Warp time so it goes faster when mod_time is closer to 0.5.
            return 4*mod_time - math.sin(4*math.pi*mod_time) * 0.5/math.pi

        # When mod_time is in the range [1, 2),
        # warp time linearly but make it continuous at mod_time=1 and mod_time=0=2.
        return mod_time*2 + 1

    def get_crawl_progress(self, time, offset):
        """
        Loop and warp time so it can be used to progress
        along a spline defined by three bezier curves.
        One quarter of the time is allocated for the first two
        bezier curves and the other three are allocated to the last one.

        Args:
            time (float): The current time in seconds.
            offset (float): The amount to offset the step by in time,
            1 for the step/stride time, 0.5 for half of it, etc.
        
        Returns:
            A float in the range [0, 3) representing how far along
            the spline the current foot position should be,
            where [0, 1) is on the first bezier curve,
            [1, 2) is on the second, and [2, 3) is on the third.
        """
        # Scale time with self._t_scale
        scaled_time = time * self._t_scale

        # Offset time
        offset_time = scaled_time + offset

        # Loop the time to the range [0, 1)
        mod_time = offset_time % 1
        assert 0 <= mod_time < 1

        # When mod_time is in the range [0, 1):
        if 0 <= mod_time < 0.25:
            # Warp time so it goes faster when mod_time is closer to 0.5.
            return 8*mod_time - math.sin(8*math.pi*mod_time)*0.833333333333333/math.pi

        # When mod_time is in the range [1, 4),
        # warp time linearly but make it continuous at mod_time=1 and mod_time=0=2.
        return (4*mod_time + 5) * 0.333333333333333

    def interpolate_bezier(self, t, foot):
        """
        Find the point on the foot path spline that
        corresponds to the current progress along it.

        Args:
            t (float): in the range [0, 3) representing how far along
            the spline the current foot position should be,
            where [0, 1) is on the first bezier curve,
            [1, 2) is on the second, and [2, 3) is on the third.
            foot (FootState): The amount to scale the
            resulting x, y, & z values by.
        
        Returns:
            position (Point): The x, y, & z coordinates of the
            current point on the foot path in meters.
        """
        # Decompose t into the index of a bezier curve and progress on it.
        index = int(t)
        t = t - index
        nt = 1 - t # Negative t, goes from 1 to 0 with time instead of 0 to 1.
        b = self._path[index] # The bezier curve.

        # Find the x=y and z on that bezier curve at t
        xy = b[0][0]*nt*nt*nt + b[1][0]*3*nt*nt*t + b[2][0]*3*nt*t*t + b[3][0]*t*t*t
        z = b[0][1]*nt*nt*nt + b[1][1]*3*nt*nt*t + b[2][1]*3*nt*t*t + b[3][1]*t*t*t

        # Scale x, y, & z with their scaling attributes and return.
        position = Point()
        position.x = xy * foot.x_scale + self._x_balance_offset
        position.y = xy * foot.y_scale + self._y_balance_offset
        position.z = z * foot.z_scale + self._stoop_height
        return position

    def trot(self, time):
        """
        Calculate the foot positions based on time for a trotting gait
        where the front left & back right are stepping when
        the front right and back left are striding and vise versa.

        Args:
            time (float): The current time in seconds.
        
        Returns:
            A tuple of Points representing the positions
            that the feet should be in in 3D space.
        """
        # Get the progress of each foot.
        t1 = self.get_trot_progress(time, 0)
        t2 = self.get_trot_progress(time, 0.5)

        # Calculate the position of each foot.
        fl_pos = self.interpolate_bezier(t1, self.feet.fl)
        bl_pos = self.interpolate_bezier(t2, self.feet.bl)
        br_pos = self.interpolate_bezier(t1, self.feet.br)
        fr_pos = self.interpolate_bezier(t2, self.feet.fr)

        # Rotate each foot position to account for the angle of the body.
        fl_pos = self.rotate_point(
            fl_pos, self._body_pitch, self._body_roll,
            -self.feet.fl.x_offset, -self.feet.fl.y_offset, self._cor_height
        )
        bl_pos = self.rotate_point(
            bl_pos, self._body_pitch, self._body_roll,
            -self.feet.bl.x_offset, -self.feet.bl.y_offset, self._cor_height
        )
        br_pos = self.rotate_point(
            br_pos, self._body_pitch, self._body_roll,
            -self.feet.br.x_offset, -self.feet.br.y_offset, self._cor_height
        )
        fr_pos = self.rotate_point(
            fr_pos, self._body_pitch, self._body_roll,
            -self.feet.fr.x_offset, -self.feet.fr.y_offset, self._cor_height
        )

        # Return them as a tuple.
        return (fl_pos, bl_pos, br_pos, fr_pos)

    def crawl(self, time):
        """
        Calculate the foot positions based on time for a trotting gait
        where the front left & back right are stepping when
        the front right and back left are striding and vise versa.

        Args:
            time (float): The current time in seconds.
        
        Returns:
            A tuple of Points representing the positions
            that the feet should be in in 3D space.
        """
        # Get the progress of each foot.
        tfl = self.get_crawl_progress(time, 0)
        tbl = self.get_crawl_progress(time, 0.5)
        tbr = self.get_crawl_progress(time, 0.25)
        tfr = self.get_crawl_progress(time, 0.75)

        # Calculate the position of each foot.
        fl_pos = self.interpolate_bezier(tfl, self.feet.fl)
        bl_pos = self.interpolate_bezier(tbl, self.feet.bl)
        br_pos = self.interpolate_bezier(tbr, self.feet.br)
        fr_pos = self.interpolate_bezier(tfr, self.feet.fr)

        # Rotate each foot position to account for the angle of the body.
        fl_pos = self.rotate_point(
            fl_pos, self._body_pitch, self._body_roll,
            -self.feet.fl.x_offset, -self.feet.fl.y_offset, self._cor_height
        )
        bl_pos = self.rotate_point(
            bl_pos, self._body_pitch, self._body_roll,
            -self.feet.bl.x_offset, -self.feet.bl.y_offset, self._cor_height
        )
        br_pos = self.rotate_point(
            br_pos, self._body_pitch, self._body_roll,
            -self.feet.br.x_offset, -self.feet.br.y_offset, self._cor_height
        )
        fr_pos = self.rotate_point(
            fr_pos, self._body_pitch, self._body_roll,
            -self.feet.fr.x_offset, -self.feet.fr.y_offset, self._cor_height
        )

        # Return them as a tuple.
        return (fl_pos, bl_pos, br_pos, fr_pos)

    def set_target_vel(self, x_vel, y_vel, angular_vel):
        """
        Update the target velocities of each foot
        to match a new robot target velocity.

        Args:
            x_vel (float): The target velocity of the robot
            in the x direction in meters per second.
            y_vel (float): The target velocity of the robot
            in the y direction in meters per second.
            angular_vel (float): The target angular velocity
            of the robot in radians per second.
        """
        for foot in self.feet:
            foot.x_target = (x_vel - foot.y_offset * angular_vel
            ) / self._t_scale

            foot.y_target = (y_vel + foot.x_offset * angular_vel
            ) / self._t_scale

    def increment_velocity(self, dt):
        """
        Move the foot scalars closer to matching their target velocities.
        Limit all scalars but keep them proportional.

        Args:
            dt: The amount of time since the last increment.
        """
        increment = self._acceleration * dt
        all_scale = 1.0 # The amount to scale all x and y scalers by
        # such that they all fit within their limits.

        # Increment all x & y scalars and find out how low all_scale needs to be.
        for foot in self.feet:
            foot.increment_scalars(increment)
            if abs(foot.x_scale) > foot.x_limit:
                all_scale = min(all_scale, foot.x_limit / abs(foot.x_scale))
            if abs(foot.y_scale) > foot.y_limit:
                all_scale = min(all_scale, foot.y_limit / abs(foot.y_scale))

        # Scale all x & y scalars by all_scale and update the z scalars.
        for foot in self.feet:
            foot.scale_xy_scalars(all_scale)
            foot.update_z_scale(self._step_height_scale, self._prance_height)

        # Move prance height closer to its target.
        increment = math.copysign(
            self._acceleration * dt,
            self.target_prance_height - self._prance_height
        )
        self._prance_height += increment
        diff = self.target_prance_height - self._prance_height
        if abs(diff) < increment:
            self._prance_height = self.target_prance_height
        else:
            self._prance_height += math.copysign(increment, diff)

    def increment_angle(self, dt):
        """
        Move the angle of the body closer to its target values
        limit it to its maxima.
        """
        # Move body pitch closer to its target.
        increment = math.copysign(
            self._body_angle_velocity * dt,
            self.target_pitch - self._body_pitch
        )
        self._body_pitch += increment
        diff = self.target_pitch - self._body_pitch
        if abs(diff) < increment:
            self._body_pitch = self.target_pitch
        else:
            self._body_pitch += math.copysign(increment, diff)

        # Clamp body pitch to its maximum.
        if abs(self._body_pitch) > self._max_body_pitch:
            self._body_pitch = math.copysign(
                self._max_body_pitch, self._body_pitch
            )

        # Move body roll closer to its target.
        increment = math.copysign(
            self._body_angle_velocity * dt,
            self.target_roll - self._body_roll
        )
        self._body_roll += increment
        diff = self.target_roll - self._body_roll
        if abs(diff) < increment:
            self._body_roll = self.target_roll
        else:
            self._body_roll += math.copysign(increment, diff)

        # Clamp body roll to its maximum.
        if abs(self._body_roll) > self._max_body_roll:
            self._body_roll = math.copysign(
                self._max_body_roll, self._body_roll
            )

        # Move stoop height closer to its target.
        increment = math.copysign(
            self._acceleration * dt,
            self.target_stoop_height - self._stoop_height
        )
        self._stoop_height += increment
        diff = self.target_stoop_height - self._stoop_height
        if abs(diff) < increment:
            self._stoop_height = self.target_stoop_height
        else:
            self._stoop_height += math.copysign(increment, diff)

    def rotate_point(self, point, pitch, roll, cor_x, cor_y, cor_z):
        """
        Rotate a point with specified pitch and roll angles and center of rotation.

        Args:
            point (Point): The point to rotate.
            pitch (float): The angle to rotate it by in the y direction.
            roll (float): The angle to rotate it by in the x direction.
            cor_x (float): The x component of the center of rotation.
            cor_y (float): The y component of the center of rotation.
            cor_z (float): The z component of the center of rotation.

        Returns:
            A Point representing the point after being rotated.
        """
        # Translate the x and z coordinates of the point so the COR is at the origin.
        translated_x = point.x - cor_x
        translated_y = point.y - cor_y
        translated_z = point.z - cor_z

        # Rotate the point about the origin.
        sin_pitch = math.sin(pitch)
        cos_pitch = math.cos(pitch)
        sin_roll = math.sin(roll)
        cos_roll = math.cos(roll)
        pitched_x = translated_x * cos_pitch - translated_z * sin_pitch
        pitched_z = translated_x * sin_pitch + translated_z * cos_pitch
        rolled_y = translated_y * cos_roll - pitched_z * sin_roll
        rolled_pitched_z = translated_y * sin_roll + pitched_z * cos_roll

        # Translate the x, y, and z coordinates back and return the result.
        return Point(
            x = pitched_x + cor_x,
            y = rolled_y + cor_y,
            z = rolled_pitched_z + cor_z
        )


class FootState():
    """
    Store the scaling attributes of the path for a foot.

    Attributes:
        _x_scale (float): The amount the foot path is scaled in the x direction.
        _y_scale (float): The amount the foot path is scaled in the y direction.
        _z_scale (float): The amount the foot path is scaled in the z direction.
        x_target (float): The target value for _x_scale.
        y_target (float): The target value for _y_scale.
        _x_offset (float): The distance from the robot's center of rotation to
        the foot's center of oscillation in the x direction.
        _y_offset (float): The distance from the robot's center of rotation to
        the foot's center of oscillation in the y direction.
        _x_limit (float): The maximum value of x_scale.
        _y_limit (float): The maximum value of y_scale.
        _z_limit (float): The maximum value of z_scale.
    """
    def __init__(self, offsets, limits):
        """
        Initialize the attributes.

        Args:
            offsets (list[2]<float>): The distance from the robot's center of rotation to
            the foot's center of oscillation in the x & y directions.
            limits (tuple[3]<float>): The maximum value of x, y, & z scale.
        """
        self._x_scale = 0.0
        self._y_scale = 0.0
        self._z_scale = 0.0
        self.x_target = 0.0
        self.y_target = 0.0
        self._x_offset = offsets[0]
        self._y_offset = offsets[1]
        self._x_limit = limits[0]
        self._y_limit = limits[1]
        self._z_limit = limits[2]

    def increment_scalars(self, increment):
        """
        Move the scalars towards target values by an increment.

        Args:
            increment (float): The maximum amount to change each value by.
        """
        # For the x & y scaling attributes:
            # Calculate the difference between the current value and target value.

            # If the absolute value of that difference is less than the max increment:
                # Set the value to the target value.

            # Otherwise move the value towards the target value by the increment

        # For x_scale:
        x_diff = self.x_target - self._x_scale
        if abs(x_diff) < increment:
            self._x_scale = self.x_target
        else:
            self._x_scale += math.copysign(increment, x_diff)

        # For y_scale:
        y_diff = self.y_target - self._y_scale
        if abs(y_diff) < increment:
            self._y_scale = self.y_target
        else:
            self._y_scale += math.copysign(increment, y_diff)

    def scale_xy_scalars(self, scale):
        """
        Scale the x_scale and y_scale by a scalar.

        Args:
            scale (float): The amount to scale x_scale and y_scale by.
        
        Raises:
            ValueError: If scale is negative.
            ValueError: If x or y scale is scaled to be above its limit.
        """
        if scale < 0:
            raise ValueError("Scalar cannot be negative.")
        self._x_scale *= scale
        self._y_scale *= scale
        if self._x_scale > self._x_limit or self._y_scale > self._y_limit:
            raise ValueError("Scalar scaled outside of limit.")

    def update_z_scale(self, multiplier, addition):
        """
        Set z_scale to be the half the length of the step times a multiplier
        plus an addition and clamp it to not exceed its limit.

        Args:
            multiplier (float): The ratio of the height of the step animation
            to half of the step length.
            addition (float): The amount to add to the step height after multiplying it.
        """
        self._z_scale = math.sqrt(
            self._y_scale * self._y_scale +
            self._x_scale * self._x_scale
        ) * multiplier + addition
        if self._z_scale > self._z_limit:
            self._z_scale = self._z_limit

    @property
    def x_scale(self):
        """ Get x_scale """
        return self._x_scale

    @property
    def y_scale(self):
        """ Get y_scale """
        return self._y_scale

    @property
    def z_scale(self):
        """ Get z_scale """
        return self._z_scale

    @property
    def x_offset(self):
        """ Get x_offset """
        return self._x_offset

    @property
    def y_offset(self):
        """ Get y_offset """
        return self._y_offset

    @property
    def x_limit(self):
        """ Get x_limit """
        return self._x_limit

    @property
    def y_limit(self):
        """ Get y_limit """
        return self._y_limit

    @property
    def z_limit(self):
        """ Get z_limit """
        return self._z_limit
