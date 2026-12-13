import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_share = get_package_share_directory('rocker_bogie_sim')
    desc_share = get_package_share_directory('rocker_bogie_description')
    ctrl_share = get_package_share_directory('rocker_bogie_control')
    nav_share = get_package_share_directory('rocker_bogie_navigation')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    default_urdf = os.path.join(desc_share, 'urdf', 'rover.urdf.xacro')
    default_world = os.path.join(sim_share, 'worlds', 'outdoor_uneven.sdf')
    default_controllers = os.path.join(sim_share, 'config', 'sim_controllers.yaml')
    default_bridge = os.path.join(sim_share, 'config', 'gz_bridge.yaml')

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='true',
        description='Run Gazebo Sim headless (-s -r) without GUI',
    )
    launch_nav_arg = DeclareLaunchArgument(
        'launch_nav',
        default_value='true',
        description='Also start EKF + RTAB-Map + Nav2 (slam_nav2.launch.py)',
    )
    enable_sim_camera_arg = DeclareLaunchArgument(
        'enable_sim_camera',
        default_value='true',
        description='Enable Gazebo RGB-D camera rendering (set false on headless Pi without GPU/X11)',
    )
    enable_steering_arg = DeclareLaunchArgument(
        'enable_steering',
        default_value='false',
        description='Enable 4-corner steering joints & Ackermann/point-turn mode (false = 6-wheel skid-steer)',
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Path to Gazebo SDF world file',
    )

    gz_args = PythonExpression([
        "'--headless-rendering -s -r ' + '", LaunchConfiguration('world'), "' if '",
        LaunchConfiguration('headless'), "' == 'true' else '-r ' + '",
        LaunchConfiguration('world'), "'"
    ])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    robot_description = ParameterValue(
        Command([
            'xacro ',
            default_urdf,
            ' use_sim:=true enable_sim_camera:=',
            LaunchConfiguration('enable_sim_camera'),
            ' enable_steering:=',
            LaunchConfiguration('enable_steering'),
            ' sim_controllers_file:=',
            default_controllers,
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'rocker_bogie_rover',
            '-topic', 'robot_description',
            '-z', '0.35',
        ],
        output='screen',
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': default_bridge, 'use_sim_time': True}],
        output='screen',
    )

    world_markers = Node(
        package='rocker_bogie_sim',
        executable='world_markers.py',
        parameters=[{
            'world': LaunchConfiguration('world'),
            'use_sim_time': True,
            'publish_gt_tf': PythonExpression([
                "'", LaunchConfiguration('launch_nav'), "' != 'true'"
            ]),
        }],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    wheel_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['wheel_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    steering_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['steering_controller', '--controller-manager', '/controller_manager'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_steering')),
    )

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ctrl_share, 'launch', 'control.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'enable_steering': LaunchConfiguration('enable_steering'),
            'publish_tf': 'false',
        }.items(),
    )

    nav_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'slam_nav2.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'launch_camera': 'false',
            'use_visual_odom': 'false',
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_nav')),
    )

    spawn_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_rover,
            on_exit=[joint_state_spawner, wheel_spawner, steering_spawner],
        )
    )

    return LaunchDescription([
        headless_arg,
        launch_nav_arg,
        enable_sim_camera_arg,
        enable_steering_arg,
        world_arg,
        gz_sim,
        robot_state_publisher,
        spawn_rover,
        gz_bridge,
        world_markers,
        spawn_controllers,
        control_launch,
        nav_launch,
    ])
