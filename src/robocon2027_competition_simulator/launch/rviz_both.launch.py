import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('robocon2027_competition_simulator')

    default_rviz_config = os.path.join(
        package_share,
        'rviz',
        'both_robots.rviz'
    )

    rviz_config = LaunchConfiguration('rviz_config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config,
            description='Duong dan file cau hinh RViz2'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_both_robots',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            remappings=[('/tf', '/tf_viz'), ('/tf_static', '/tf_static_viz')],
        ),
    ])

