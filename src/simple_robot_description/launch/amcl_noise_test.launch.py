import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('simple_robot_description')
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    noise_level = LaunchConfiguration('noise_level')
    map_file = LaunchConfiguration('map')
    amcl_params_file = LaunchConfiguration('amcl_params_file')
    noise_params_file = LaunchConfiguration('noise_params_file')

    declarations = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the Gazebo simulation clock'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start the Gazebo client'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz with the Nav2 localization view'
        ),
        DeclareLaunchArgument(
            'noise_level',
            default_value='1.0',
            description='Incremental odometry noise strength from 0.0 to 1.0'
        ),
        DeclareLaunchArgument(
            'map',
            default_value='/home/yoz/learning_ros2/map_1784967856.yaml',
            description='Full path to the saved map yaml'
        ),
        DeclareLaunchArgument(
            'amcl_params_file',
            default_value=os.path.join(
                pkg_share, 'config', 'amcl_localization.yaml'
            ),
            description='Full path to the AMCL parameter file'
        ),
        DeclareLaunchArgument(
            'noise_params_file',
            default_value=os.path.join(
                pkg_share, 'config', 'odom_noise.yaml'
            ),
            description='Full path to the odometry noise parameter file'
        ),
    ]

    # The Gazebo plugin publishes truth on a separate topic and does not publish
    # odom -> base_link. The noise node becomes the only owner of that TF.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'gui': gui,
            'odom_topic': 'ground_truth/odom',
            'publish_odom_tf': 'false',
            'odometry_frame': 'odom',
        }.items()
    )

    noise_injector = Node(
        package='simple_robot_description',
        executable='odom_noise_injector',
        name='odom_noise_injector',
        output='screen',
        parameters=[
            noise_params_file,
            {
                'use_sim_time': use_sim_time,
                'noise_level': ParameterValue(
                    noise_level, value_type=float
                ),
            },
        ]
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_bringup_share, 'launch', 'localization_launch.py'
            )
        ),
        launch_arguments={
            'map': map_file,
            'params_file': amcl_params_file,
            'use_sim_time': use_sim_time,
            'autostart': 'true',
            'use_composition': 'False',
        }.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=[
            '-d',
            os.path.join(pkg_share, 'rviz', 'amcl_noise_test.rviz'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz)
    )

    return LaunchDescription(
        declarations + [
            gazebo,
            noise_injector,
            # Give Gazebo time to spawn the robot and start /scan and /odom.
            TimerAction(period=3.0, actions=[localization]),
            rviz_node,
        ]
    )
