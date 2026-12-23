import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share_dir = get_package_share_directory('data_logger')
    marker = '/install/data_logger/share/data_logger'
    idx = share_dir.find(marker)
    if idx != -1:
        default_log_dir = os.path.join(share_dir[:idx], 'data_log')
    else:
        default_log_dir = os.path.expanduser('~/data_log')

    log_dir_arg = DeclareLaunchArgument(
        'log_dir',
        default_value=default_log_dir,
        description='Directory where CSV logs will be stored',
    )

    return LaunchDescription([
        log_dir_arg,
        Node(
            package='data_logger',
            executable='data_logger',
            namespace='',
            parameters=[{'log_dir': LaunchConfiguration('log_dir')}],
            respawn=True,
        ),
    ])
