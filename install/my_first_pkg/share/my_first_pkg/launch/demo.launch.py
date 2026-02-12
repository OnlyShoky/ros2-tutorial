from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    
    # Declare an argument
    rate_arg = DeclareLaunchArgument(
        'rate',
        default_value='1.0',
        description='Publishing rate in Hz'
    )
    
    publisher_node = Node(
        package='my_first_pkg',
        executable='simple_publisher',
        name='my_publisher',
        output='screen',
        parameters=[
            {'publish_rate': LaunchConfiguration('rate')}
        ]
    )
    
    return LaunchDescription([
        rate_arg,
        publisher_node,
    ])