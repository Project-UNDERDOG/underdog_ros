from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='underdog',
            executable='joint_angle_sender',
            name='joint_angle_sender',
        ),
        Node(
            package='underdog',
            executable='step_controller',
            name='step_controller',
        ),
        Node(
            package='underdog',
            executable='inverse_kinematics',
            name='inverse_kinematics',
        )
    ])