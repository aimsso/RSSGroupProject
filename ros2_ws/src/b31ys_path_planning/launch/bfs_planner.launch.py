from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    goal_x = LaunchConfiguration('goal_x')
    goal_y = LaunchConfiguration('goal_y')

    return LaunchDescription([

        DeclareLaunchArgument(
            'goal_x',
            default_value='1.0'
        ),

        DeclareLaunchArgument(
            'goal_y',
            default_value='-3.0'
        ),

        Node(
            package='b31ys_path_planning',
            executable='bfs_planner',
            name='bfs_planner',
            output='screen',

            parameters=[
                {
                    'goal_x': goal_x,
                    'goal_y': goal_y
                }
            ]
        ),
    ])