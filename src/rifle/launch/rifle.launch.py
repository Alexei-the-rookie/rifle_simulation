import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = 'rifle'
    pkg_share = get_package_share_directory(package_name)

    gz_args_arg = DeclareLaunchArgument(
        'gz_args',
        default_value='empty.sdf',
        description='Gazebo Sim arguments (use -s for headless)'
    )
    teleop_arg = DeclareLaunchArgument(
        'teleop',
        default_value='true',
        description='Launch teleop_twist_keyboard in xterm'
    )

    # 使用带传感器的 URDF
    urdf_file = os.path.join(pkg_share, 'urdf', 'bot_with_sensors.xacro')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'use_sim_time': True,
            'robot_description': ParameterValue(Command(['xacro ', urdf_file]), value_type=str)
        }]
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'wheel_leg_robot',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.234'
        ]
    )

    # Bridge Gazebo IMU and Clock to ROS
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen'
    )

    controllers = [
        'joint_state_broadcaster',
        'left_hip_joint_controller',
        'left_knee_joint_controller',
        'left_wheel_joint_controller',
        'right_hip_joint_controller',
        'right_knee_joint_controller',
        'right_wheel_joint_controller'
    ]

    # Gazebo 以暂停状态启动：先加载并配置控制器，避免机器人在控制上线前倒下
    configure_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['--inactive'] + controllers,
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # 发出激活请求后再解除 Gazebo 暂停，保证控制循环接手时机器人姿态未变
    startup_activator = Node(
        package=package_name,
        executable='startup_activator.py',
        output='screen',
        parameters=[{'controllers': controllers}]
    )

    # Delay start of controllers until "create" (spawn_entity) finishes
    delay_controllers_after_spawn = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_entity,
            on_exit=[configure_controllers]
        )
    )

    activate_controllers_after_configure = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=configure_controllers,
            on_exit=[startup_activator]
        )
    )

    # 纯 LQR 轮腿控制器
    lqr_controller = Node(
        package=package_name,
        executable='initial_pose_controller.py',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # 数据记录与绘图节点
    plotter_node = Node(
        package=package_name,
        executable='plotter_node.py',
        output='screen'
    )

    # 键盘控制（可选，需要 xterm）
    teleop_twist_keyboard = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='xterm -e',
        condition=IfCondition(LaunchConfiguration('teleop'))
    )

    return LaunchDescription([
        gz_args_arg,
        teleop_arg,
        gazebo_launch,
        robot_state_publisher,
        spawn_entity,
        bridge,
        delay_controllers_after_spawn,
        activate_controllers_after_configure,
        lqr_controller,
        plotter_node,
        teleop_twist_keyboard,
    ])
