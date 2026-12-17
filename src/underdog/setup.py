from glob import glob

from setuptools import find_packages, setup

package_name = 'underdog'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/'+package_name+'/config', glob('config/*')),
        ('share/'+package_name+'/launch', glob('launch/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='underdog',
    maintainer_email='underdog@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joint_angle_sender = underdog.joint_angle_sender:main',
            'joint_angle_tester = underdog.joint_angle_tester:main',
            'inverse_kinematics = underdog.inverse_kinematics:main',
            'step_controller = underdog.step_controller:main',
            'vis_node = underdog.vis_node:main',
            'calibration_node = underdog.calibration_node:main',
            'teleop = underdog.teleop:main'
        ],
    },
)
