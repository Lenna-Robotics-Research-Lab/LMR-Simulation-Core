"""Launch the LMR2 Gazebo simulation with ROS 2."""

from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

from launch.actions import SetEnvironmentVariable


def generate_launch_description():
    package = Path(get_package_share_directory('lmr2_description'))
    gz_pkg = Path(get_package_share_directory('ros_gz_sim'))
    urdf = str(package / 'urdf' / 'robot.urdf.xacro')
    world = str(package / 'worlds' / 'lmr2_world.sdf')
    description = ParameterValue(Command(['xacro ', urdf]), value_type=str)
    rviz_cfg = str(package / 'rviz' / 'gazebo.rviz')
    ros_gz_right_image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/lmr2/stereo_camera/right/image_raw"]
    )
    ros_gz_left_image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/lmr2/stereo_camera/left/image_raw"]
    )
    
    return LaunchDescription([
        SetEnvironmentVariable('GALLIUM_DRIVER', 'd3d12'), # for WSL graphics settings you can comment this if you do not use it
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA'), # for WSL graphics settings you can comment this if you do not use it
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz2'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.045'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('gui', default_value='false', description='Start Gazebo GUI'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_pkg / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': [
                    PythonExpression([
                        "'' if '", LaunchConfiguration('gui'),
                        "'.lower() == 'true' else '-s '"
                    ]),
                    ' -v 3 ',
                    world
                ]
            }.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='lmr2_robot_state_publisher', output='screen',
             parameters=[{'robot_description': description, 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', name='spawn_lmr2', output='screen',
             arguments=['-world', 'lmr2_world', '-name', 'lmr2',
                        '-topic', '/robot_description',
                        '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                        '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='lmr2_bridge',
             output='screen', parameters=[{'config_file': str(package / 'config' / 'bridge.yaml'),
                                           'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', rviz_cfg], parameters=[{'use_sim_time': True}],
             additional_env={'QT_QPA_PLATFORM': 'xcb'},
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(
            package='ros_gz_bridge',
            name='world_control_bridge',
            executable='parameter_bridge',
            arguments=['/world/lmr2_world/control@ros_gz_interfaces/srv/ControlWorld'],
            output='screen'
        ),
        Node(
            package='ros_gz_bridge',
            name='pause_bridge',
            executable='parameter_bridge',
            arguments=['/world/lmr2_world/stats@ros_gz_interfaces/msg/WorldStatistics[gz.msgs.WorldStatistics']

        ),
        Node(
            package='gazebo_pacer',
            executable='pacer_bridge',
            output='screen'
        ),
        ros_gz_right_image_bridge,
        ros_gz_left_image_bridge,
    ])
