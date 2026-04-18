from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    # 声明串口路径参数（命令行传入，优先级高于params.yaml）
    serial_port_arg = DeclareLaunchArgument(
        'serial',
        default_value='/dev/pts/5',
        description='Serial port device path'
    )

    # 加载全局参数文件
    params_file = PathJoinSubstitution(
        [FindPackageShare('homework_bringup'), 'config', 'params.yaml']
    )

    # 1. 检测节点
    detector_node = Node(
        package='rm_aim_detector',
        executable='armor_detector_node',
        name='armor_detector',
        parameters=[params_file],
        output='screen'
    )

    # 2. 跟踪节点
    tracker_node = Node(
        package='rm_aim_tracker',
        executable='armor_tracker_node',
        name='armor_tracker',
        parameters=[params_file],
        output='screen'
    )

    # 3. 控制节点（覆盖串口参数）
    controller_node = Node(
        package='rm_aim_controller',
        executable='aim_controller_node',
        name='aim_controller',
        parameters=[
            params_file,
            {'serial.port': LaunchConfiguration('serial')}
        ],
        output='screen'
    )

    return LaunchDescription([
        serial_port_arg,
        detector_node,
        tracker_node,
        controller_node
    ])
