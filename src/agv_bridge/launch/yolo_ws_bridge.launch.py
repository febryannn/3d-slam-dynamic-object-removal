from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("listen_ip", default_value="0.0.0.0"),
        DeclareLaunchArgument("listen_port", default_value="8766"),
        DeclareLaunchArgument("odom_topic", default_value="/yolo/odom"),
        DeclareLaunchArgument("json_topic", default_value="/yolo/marker_json"),
        DeclareLaunchArgument("frame_id", default_value="yolo_start"),
        DeclareLaunchArgument("child_frame_id", default_value="yolo_base_link"),
        DeclareLaunchArgument("stamp_source", default_value="yolo_capture_time"),
        DeclareLaunchArgument("max_clock_skew_warn_s", default_value="0.05"),
        Node(
            package="agv_bridge",
            executable="yolo_ws_bridge_node.py",
            name="yolo_ws_bridge_node",
            output="screen",
            parameters=[{
                "listen_ip": LaunchConfiguration("listen_ip"),
                "listen_port": LaunchConfiguration("listen_port"),
                "odom_topic": LaunchConfiguration("odom_topic"),
                "json_topic": LaunchConfiguration("json_topic"),
                "frame_id": LaunchConfiguration("frame_id"),
                "child_frame_id": LaunchConfiguration("child_frame_id"),
                "stamp_source": LaunchConfiguration("stamp_source"),
                "max_clock_skew_warn_s": LaunchConfiguration("max_clock_skew_warn_s"),
            }],
        ),
    ])
