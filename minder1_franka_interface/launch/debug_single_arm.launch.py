from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'arm_id',
            default_value='right_arm',
            description='Select the arm to use, could be: left_arm, right_arm'),
        DeclareLaunchArgument(
            'client_id',
            default_value='jp',
            description='Select the client to use, could be: jp, jt, cp, '
                        'representing joint positions, joint torques, Cartesian pose'),
        Node(
            package='minder1_franka_interface',
            executable='minder1_franka_debug_single_arm',
            output='screen',
            parameters=[{
                'arm_id': LaunchConfiguration('arm_id'),
                'client_id': LaunchConfiguration('client_id')
            }],
        )
    ])
