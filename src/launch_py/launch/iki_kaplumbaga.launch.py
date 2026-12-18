from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    hiz1_arg = DeclareLaunchArgument(
        'hiz1',
        default_value='1.0',
        description='Birinci kaplumbaganin dogrusal hizi'
    )

    hiz2_arg = DeclareLaunchArgument(
        'hiz2',
        default_value='1.5',
        description='Ikinci kaplumbaganin dogrusal hizi'
    )

    config_file = os.path.join(
        get_package_share_directory('launch_py'),
        'config',
        'kaplumbaga_params.yaml'
    )

    turtle1 = Node(
        package='turtlesim',
        executable='turtlesim_node',
        namespace='kt1',
        name='sim',
        output='screen'
    )

    turtle2 = Node(
        package='turtlesim',
        executable='turtlesim_node',
        namespace='kt2',
        name='sim',
        output='screen'
    )

    hareket1 = Node(
        package='launch_py',
        executable='daire_param',
        namespace='kt1',
        name='daire_param',
        parameters=[config_file, {
            'speed': LaunchConfiguration('hiz1')
        }],
        remappings=[('turtle1/cmd_vel', 'sim/turtle1/cmd_vel')],
        output='screen'
    )

    hareket2 = Node(
        package='launch_py',
        executable='daire_param',
        namespace='kt2',
        name='daire_param',
        parameters=[config_file, {
            'speed': LaunchConfiguration('hiz2')
        }],
        remappings=[('turtle1/cmd_vel', 'sim/turtle1/cmd_vel')],
        output='screen'
    )

    return LaunchDescription([
        hiz1_arg,
        hiz2_arg,
        turtle1,
        turtle2,
        hareket1,
        hareket2
    ])
