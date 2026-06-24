import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    teleop_share = get_package_share_directory('teleop_node')
    web_dir = os.path.join(teleop_share, 'web_teleop')

    rosbridge_launch = os.path.join(
        get_package_share_directory('rosbridge_server'),
        'launch', 'rosbridge_websocket_launch.xml')

    return LaunchDescription([
        # ── Argumen ───────────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'ws_port', default_value='9090',
            description='Port WebSocket rosbridge'),
        DeclareLaunchArgument(
            'http_port', default_value='8080',
            description='Port HTTP server untuk halaman web teleop'),

        # ── 1. UDP node — kirim velocity ke STM32 ────────────────────────────
        # JANGAN jalankan launch ini bersamaan dengan SLAM launch
        # (keduanya punya udp_node → konflik port 8888)
        Node(
            package='agv_bridge',
            executable='udp_node',
            name='udp_node',
            output='screen',
        ),

        # ── 2. teleop_node ────────────────────────────────────────────────────
        Node(
            package='teleop_node',
            executable='teleop_node',
            name='teleop_node',
            output='screen',
        ),

        # ── 3. rosbridge WebSocket server ─────────────────────────────────────
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(rosbridge_launch),
            launch_arguments={'port': LaunchConfiguration('ws_port')}.items(),
        ),

        # ── 4. HTTP server untuk file web teleop ──────────────────────────────
        ExecuteProcess(
            cmd=[
                'python3', '-m', 'http.server',
                LaunchConfiguration('http_port'),
                '--directory', web_dir,
            ],
            name='http_server',
            output='screen',
        ),
    ])
