import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    package_share = (
        get_package_share_directory(
            'b31ys_path_planning'
        )
    )

    map_file = os.path.join(
        package_share,
        'maps',
        'my_playground_easy_map.yaml'
    )

    return LaunchDescription([

        # Map server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',

            output='screen',

            parameters=[
                {
                    'yaml_filename': map_file
                }
            ]
        ),

        # Automatically activate map_server
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',

            output='screen',

            parameters=[
                {
                    'autostart': True,
                    'node_names': [
                        'map_server'
                    ]
                }
            ]
        ),

        # Same assumption as original assignment:
        # map -> odom is known exactly.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom',

            arguments=[
                '--x', '0',
                '--y', '0',
                '--z', '0',

                '--roll', '0',
                '--pitch', '0',
                '--yaw', '0',

                '--frame-id', 'map',
                '--child-frame-id', 'odom'
            ]
        ),
    ])