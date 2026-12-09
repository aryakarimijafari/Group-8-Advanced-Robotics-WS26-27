from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='birdseye_navigation',
            executable='birdseye_node',
            output='screen'
        ),
        Node(
            package='birdseye_navigation',
            executable='lane_detection',
            output='screen'
        ),
        Node(
            package='birdseye_navigation',
            executable='odometry',
            parameters=[{'use_imu': False}],
            output='screen'
        ),
        Node(
            package='birdseye_navigation',
            executable='navigation',
            parameters=[{'sensor_assisted': False}],
            output='screen'
        )
    ])
