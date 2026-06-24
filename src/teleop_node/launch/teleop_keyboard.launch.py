"""
Launch keyboard teleop + UDP node.

Usage:
  ros2 launch teleop_node teleop_keyboard.launch.py

Catatan:
  teleop_node dibuka di terminal xterm tersendiri supaya keyboard bisa ditangkap
  dengan benar (getch() butuh stdin eksklusif). Pastikan xterm ter-install:
    sudo apt install xterm
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([

        # ── UDP bridge ke STM32 ───────────────────────────────────────────────
        Node(
            package='agv_bridge',
            executable='udp_node',
            name='udp_node',
            output='screen',
        ),

        # ── Keyboard teleop di xterm tersendiri ───────────────────────────────
        # xterm diperlukan karena getch() butuh stdin eksklusif
        Node(
            package='teleop_node',
            executable='teleop_node',
            name='teleop_node',
            output='screen',
            prefix='xterm -e',
        ),
    ])
