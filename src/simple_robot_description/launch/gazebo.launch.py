import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration

def generate_launch_description():
    pkg_share = get_package_share_directory('simple_robot_description')
    urdf_file = os.path.join(pkg_share, 'urdf', 'tourobo_v2.xacro')
    world_path = os.path.join(
        pkg_share,
        'worlds',
        'my_world.world'
    )
    model_path = os.path.join(pkg_share, 'launch', 'models')
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    gazebo_model_path = os.pathsep.join(
        path for path in [model_path, existing_model_path] if path
    )
    gui = LaunchConfiguration('gui')
    odom_topic = LaunchConfiguration('odom_topic')
    publish_odom_tf = LaunchConfiguration('publish_odom_tf')
    odometry_frame = LaunchConfiguration('odometry_frame')

    declare_gui = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Start the Gazebo client'
    )
    declare_odom_topic = DeclareLaunchArgument(
        'odom_topic',
        default_value='odom',
        description='Planar Move odometry output topic'
    )
    declare_publish_odom_tf = DeclareLaunchArgument(
        'publish_odom_tf',
        default_value='true',
        description='Let Planar Move publish odom -> base_link'
    )
    declare_odometry_frame = DeclareLaunchArgument(
        'odometry_frame',
        default_value='odom',
        description='Frame ID used by the Planar Move odometry output'
    )

    # Allow model://tourobo_field to resolve without shell-specific setup.
    set_gazebo_model_path = SetEnvironmentVariable(
        'GAZEBO_MODEL_PATH',
        gazebo_model_path
    )

    # 1. Robot State Publisher (using xacro command to parse)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': Command([
                'xacro ', urdf_file,
                ' odom_topic:=', odom_topic,
                ' publish_odom_tf:=', publish_odom_tf,
                ' odometry_frame:=', odometry_frame,
            ]),
            'use_sim_time': True
        }]
    )

    # 2. Gazebo
    gazebo_share = get_package_share_directory('gazebo_ros')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_path,
            'gui': gui,
        }.items()
    )

    # 3. Spawn entity
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
        '-entity', 'odm_robot',
        '-topic', 'robot_description',
        '-x', '0.6',
        '-y', '4.4',
        '-z', '-0.05',
        # '-R', '0.0',
        # '-P', '0.0',
        # '-Y', '1.5708',
        ],
        output='screen'
    )

    # 4. Velocity Smoother Node
    velocity_smoother_node = Node(
        package='simple_robot_description',
        executable='velocity_smoother',
        output='screen'
    )

    return LaunchDescription([
        declare_gui,
        declare_odom_topic,
        declare_publish_odom_tf,
        declare_odometry_frame,
        set_gazebo_model_path,
        robot_state_publisher,
        gazebo,
        spawn_entity,
        velocity_smoother_node
    ])
