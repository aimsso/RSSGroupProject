import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)

from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    assignment_share = get_package_share_directory(
        'b31ys_path_planning'
    )

    rosbot_gazebo_share = get_package_share_directory(
        'rosbot_gazebo'
    )

    husarion_worlds_share = get_package_share_directory(
        'husarion_gz_worlds'
    )

    # ---------------------------------------------------------
    # Assignment resources
    # ---------------------------------------------------------

    world_file = os.path.join(
        husarion_worlds_share,
        'worlds',
        'husarion_office.sdf'
    )

    rviz_file = os.path.join(
        assignment_share,
        'config',
        'assignment.rviz'
    )

    models_dir = os.path.join(
        assignment_share,
        'models'
    )

    # ---------------------------------------------------------
    # Gazebo resource path
    # ---------------------------------------------------------

    existing_gz_path = os.environ.get(
        'GZ_SIM_RESOURCE_PATH',
        ''
    )

    if existing_gz_path:
        gz_resource_path = (
            models_dir
            + os.pathsep
            + existing_gz_path
        )
    else:
        gz_resource_path = models_dir

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=gz_resource_path
    )

    # ---------------------------------------------------------
    # Working Husarion simulation
    # ---------------------------------------------------------

    rosbot_simulation = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            os.path.join(
                rosbot_gazebo_share,
                'launch',
                'simulation.launch.py'
            )
        ),

        launch_arguments={
            'robot_model': 'rosbot',

            'gz_world': world_file,

            'rviz': 'False',

            'gz_headless_mode': 'False',

            'gz_log_level': '2',

            'x': '0.0',
            'y': '0.0',
            'z': '0.0',

            'roll': '0.0',
            'pitch': '0.0',
            'yaw': '0.0',
        }.items()
    )

    # ---------------------------------------------------------
    # Static occupancy map
    # ---------------------------------------------------------

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',

        output='screen',

        parameters=[
            {
                'use_sim_time': True,
            }
        ]
    )

    # map_server is a lifecycle node, so activate it automatically
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',

        output='screen',

        parameters=[
            {
                'autostart': True,
                'node_names': [
                    'map_server'
                ],
                'use_sim_time': True,
            }
        ]
    )

    # ---------------------------------------------------------
    # Original assignment assumption:
    #
    # map -> odom = identity
    # ---------------------------------------------------------

    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_broadcaster',

        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',

            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',

            '--frame-id', 'map',
            '--child-frame-id', 'odom',
        ],

        parameters=[
            {
                'use_sim_time': True,
            }
        ]
    )

    # ---------------------------------------------------------
    # Assignment RViz
    # ---------------------------------------------------------

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',

        output='screen',

        arguments=[
            '-d',
            rviz_file,
        ],

        parameters=[
            {
                'use_sim_time': True,
            }
        ]
    )

    return LaunchDescription([
        set_gz_resource_path,

        rosbot_simulation,

        map_server,
        lifecycle_manager,

        map_to_odom,

        rviz,
    ])
