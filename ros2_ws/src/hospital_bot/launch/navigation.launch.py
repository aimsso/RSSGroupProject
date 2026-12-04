import os

from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    DeclareLaunchArgument
)

from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    assignment_share = get_package_share_directory(
        'hospital_bot'
    )

    rosbot_gazebo_share = get_package_share_directory(
        'rosbot_gazebo'
    )

    # ---------------------------------------------------------
    # Assignment resources
    # ---------------------------------------------------------

    rviz_file = os.path.join(
        assignment_share,
        'config',
        'assignment.rviz'
    )

    models_dir = os.path.join(
        assignment_share,
        'models'
    )
    
    map_file = os.path.join(
        assignment_share,
        'maps',
        'sim_map.yaml'
    )
    
    amcl_config_file = os.path.join(
        assignment_share,
        'config',
        'amcl.yaml'
    )

    nav_con_config_file = os.path.join(
        assignment_share,
        'config',
        'param.yaml'
    )
    
    num_samples = LaunchConfiguration('num_samples')
    k_neighbours = LaunchConfiguration('k_neighbours')
    random_seed = LaunchConfiguration('random_seed')
    robot_radius = LaunchConfiguration('robot_radius')
    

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
    # Working Husarion simulationf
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

            'rviz': 'False' ,

            'gz_headless_mode': 'False',

            'gz_log_level': '2',    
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
                'yaml_filename': map_file,
            }
        ]
    )
    
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',

        output='screen',

        parameters=[amcl_config_file, {"use_sim_time": True}],
    )

    nav_controller = Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                name='controller_server',
                # respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[nav_con_config_file],)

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
                    'map_server',
                    'amcl',
                    'controller_server'
                ],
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
    
    prm_planner = Node(
        package='hospital_bot',
        executable='prm_planner',
        name='prm_planner',

        output='screen',

        parameters=[
        {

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
    path_follower = Node(
            package='hospital_bot',
            executable='path_follower',
            name='path_follower',
    
            output='screen',
    
            parameters=[            
                {
                'use_sim_time': True,
                }
            ]
            
        )


    return LaunchDescription([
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
        set_gz_resource_path,

        rosbot_simulation,

        map_server,
        lifecycle_manager,

        amcl,
        nav_controller,
        path_follower,

        rviz,
        prm_planner,
    ])
