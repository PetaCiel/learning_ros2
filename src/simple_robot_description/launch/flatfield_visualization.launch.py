import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('simple_robot_description')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    stamped_cmd_vel_topic = LaunchConfiguration('stamped_cmd_vel_topic')
    twist_frame_id = LaunchConfiguration('twist_frame_id')

    declarations = [
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start the Gazebo client'
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz with odometry and command velocity displays'
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the Gazebo simulation clock in visualization nodes'
        ),
        DeclareLaunchArgument(
            'odom_topic',
            default_value='/odom',
            description='Odometry topic displayed as an arrow trail'
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/cmd_vel',
            description='Unstamped Twist topic to visualize'
        ),
        DeclareLaunchArgument(
            'stamped_cmd_vel_topic',
            default_value='/cmd_vel_stamped',
            description='TwistStamped topic generated for RViz'
        ),
        DeclareLaunchArgument(
            'twist_frame_id',
            default_value='base_link',
            description='Frame assigned to the stamped command velocity'
        ),
    ]

    flatfield = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'flatfield.launch.py')
        ),
        launch_arguments={
            'gui': gui,
            'odom_topic': odom_topic,
            'publish_odom_tf': 'true',
            'odometry_frame': 'odom',
        }.items()
    )

    # /cmd_vel has no Header. Add the current simulation time and the frame in
    # which the command is expressed so RViz can transform and display it.
    twist_stamper = Node(
        package='twist_stamper',
        executable='twist_stamper',
        name='cmd_vel_stamper',
        output='screen',
        remappings=[
            ('cmd_vel_in', cmd_vel_topic),
            ('cmd_vel_out', stamped_cmd_vel_topic),
        ],
        parameters=[{
            'frame_id': ParameterValue(twist_frame_id, value_type=str),
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=[
            '-d',
            os.path.join(pkg_share, 'rviz', 'flatfield_visualization.rviz'),
        ],
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        remappings=[
            ('/odom', odom_topic),
            ('/cmd_vel_stamped', stamped_cmd_vel_topic),
        ],
        condition=IfCondition(rviz)
    )

    return LaunchDescription(
        declarations + [
            flatfield,
            twist_stamper,
            rviz_node,
        ]
    )
