from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument
)

from launch.substitutions import (
    LaunchConfiguration
)

from launch_ros.actions import Node


def generate_launch_description():

    student_name = LaunchConfiguration(
        'student_name'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'student_name',
            default_value='default_student'
        ),

        Node(
            package='b31ys_path_planning',
            executable='a_star_planner',
            name='a_star_planner',

            output='screen',

            parameters=[
                {
                    'student_name':
                    student_name
                }
            ]
        ),
    ])