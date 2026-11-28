from launch import LaunchDescription

from launch.actions import DeclareLaunchArgument

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    student_name = LaunchConfiguration(
        'student_name'
    )

    num_samples = LaunchConfiguration(
        'num_samples'
    )

    k_neighbours = LaunchConfiguration(
        'k_neighbours'
    )

    random_seed = LaunchConfiguration(
        'random_seed'
    )

    robot_radius = LaunchConfiguration(
        'robot_radius'
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'student_name',
            description=(
                'Student name used to generate '
                'a deterministic goal.'
            )
        ),

        DeclareLaunchArgument(
            'num_samples',
            default_value='400'
        ),

        DeclareLaunchArgument(
            'k_neighbours',
            default_value='12'
        ),

        DeclareLaunchArgument(
            'random_seed',
            default_value='42'
        ),

        DeclareLaunchArgument(
            'robot_radius',
            default_value='0.18'
        ),

        Node(
            package='b31ys_path_planning',
            executable='prm_planner',
            name='prm_planner',

            output='screen',

            parameters=[
                {
                    'student_name':
                        student_name,

                    'num_samples':
                        num_samples,

                    'k_neighbours':
                        k_neighbours,

                    'random_seed':
                        random_seed,

                    'robot_radius':
                        robot_radius,

                    'use_sim_time':
                        True,
                }
            ]
        )
    ])
