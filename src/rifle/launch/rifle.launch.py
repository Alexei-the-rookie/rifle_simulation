import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    package_name = 'rifle'
    pkg_share = get_package_share_directory(package_name)

    # Process Xacro
    xacro_file = os.path.join(pkg_share, 'urdf', 'bot_with_sensors.xacro')
    doc = xacro.process_file(xacro_file)
    robot_description_config = doc.toxml()

    # 1. Start Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    # 2. Spawn Robot
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'wheel_leg_robot',
                   '-z', '0.05', # Set to ~0.0 as URDF now has fixed world joint at 0.45m
                   '-y', '0.0',
                   '-x', '0.0',
                   '-R', '0.0',
                   '-P', '0.0',
                   '-Y', '0.0',
                   '-J', 'left_hip_joint', '-0.6',
                   '-J', 'left_knee_joint', '1.2',
                   '-J', 'right_hip_joint', '-0.6',
                   '-J', 'right_knee_joint', '1.2'],
        output='screen'
    )

    # 3. Publish Robot State
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_config, 'use_sim_time': True}]
    )

    # 4. Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'
        ],
        output='screen'
    )

    # 5. Controller Spawners (Sequenced to avoid timeouts)
    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager-timeout", "60"],
        output="screen",
    )

    load_left_hip_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_hip_joint_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    load_left_knee_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_knee_joint_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    load_left_wheel_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["left_wheel_joint_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    load_right_hip_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_hip_joint_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    load_right_knee_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_knee_joint_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    load_right_wheel_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["right_wheel_joint_controller", "--controller-manager-timeout", "60"],
        output="screen",
    )

    # Chain spawners
    spawn_jsc = load_joint_state_broadcaster
    spawn_l_hip = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_jsc,
            on_exit=[load_left_hip_controller]
        )
    )
    spawn_l_knee = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_left_hip_controller,
            on_exit=[load_left_knee_controller]
        )
    )
    spawn_l_wheel = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_left_knee_controller,
            on_exit=[load_left_wheel_controller]
        )
    )
    spawn_r_hip = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_left_wheel_controller,
            on_exit=[load_right_hip_controller]
        )
    )
    spawn_r_knee = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_right_hip_controller,
            on_exit=[load_right_knee_controller]
        )
    )
    spawn_r_wheel = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=load_right_knee_controller,
            on_exit=[load_right_wheel_controller]
        )
    )

    # 6. Custom Controller Node
    controller_node = Node(
        package=package_name,
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # 7. Plotter Node
    plotter_node = Node(
        package=package_name,
        executable='plotter_node.py',
        name='plotter_node',
        output='screen'
    )

    return LaunchDescription([
        gazebo,
        spawn_entity,
        robot_state_publisher,
        bridge,
        spawn_jsc,
        spawn_l_hip,
        spawn_l_knee,
        spawn_l_wheel,
        spawn_r_hip,
        spawn_r_knee,
        spawn_r_wheel,
        controller_node,
        plotter_node
    ])
