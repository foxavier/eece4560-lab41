import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    robot_base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('group13_robot'), 'launch', 'robot_base.launch.py')))
    return LaunchDescription([
        robot_base,
        Node(
            package='camera_ros',
            namespace='abot15',
            executable='camera_node',
            name='camera',
            parameters=[{'width': 640, 'height': 480}]
        ),
        Node(
            package='lab41_ball',
            namespace='abot15',
            executable='ball_detector',
            name='ball_detector',
            output='screen',
            parameters=[{'color': 'pink', 'image_topic': 'camera/image_raw'}]
        ),
        Node(
            package='lab41_ball',
            namespace='abot15',
            executable='ball_follower',
            name='ball_follower',
            output='screen'
        ),
    ])
