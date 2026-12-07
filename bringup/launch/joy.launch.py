from launch import LaunchDescription
from launch_ros.actions import Node

import os
# from ament_index_python.packages import get_package_share_directory
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    joy_params = PathJoinSubstitution([FindPackageShare("umrt-arm-ros-firmware"),'config','joystick.yaml'])

    if (os.environ.get("JOY_SDL_MODE", "true") == "true"):
        joy_node = Node(
                package='joy',
                executable='joy_node',
                name = 'joy_node',
                parameters=[joy_params]
             )
    else:
        joy_node = Node(
                package='joy_linux',
                executable='joy_linux_node',
	        name = 'joy_linux_node',
                parameters=[joy_params]
             )

    teleop_node = Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name = 'teleop_node',
            parameters=[joy_params],
            remappings=[("/cmd_vel", "/rover_controller/cmd_vel_unstamped")]
            )

    return LaunchDescription([
        joy_node,
        teleop_node,
    ])
