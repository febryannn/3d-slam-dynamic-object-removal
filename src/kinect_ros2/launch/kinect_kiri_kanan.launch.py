"""
Launch Kinect kiri-kanan on the second mini PC as point-cloud senders only.

Default role:
  - Mini PC 2: kinect_kiri + kinect_kanan
  - Publishes: /kinect_<name>/points at 15 Hz
  - Does not publish: /kinect_<name>/depth/image_raw or /kinect_<name>/depth/camera_info
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_STAGGER_S = 8.0

_CAMERA_MAP = {
    "depan": {"device_serial": "B00364714507122B"},
    "belakang": {"device_serial": "A00364A02354122A"},
    "kiri": {"device_serial": "B00362716167121B"},
    "kanan": {"device_index": 0},
}


def launch_setup(context, *args, **kwargs):
    del args, kwargs

    cameras_str = LaunchConfiguration("cameras").perform(context).strip()
    point_publish_rate = float(LaunchConfiguration("point_publish_rate").perform(context))
    voxel_leaf_size = float(LaunchConfiguration("voxel_leaf_size").perform(context))

    names = [c.strip() for c in cameras_str.split(",") if c.strip()]
    unknown = [name for name in names if name not in _CAMERA_MAP]
    if unknown:
        raise ValueError(
            f"Nama kamera tidak dikenal: {unknown}. "
            f"Pilihan yang valid: {list(_CAMERA_MAP.keys())}"
        )

    actions = [
        Node(
            package="kinect_ros2",
            executable="system_metrics_node",
            name="system_metrics_node",
            output="screen",
        )
    ]

    for launch_order, name in enumerate(names):
        params = dict(_CAMERA_MAP[name])
        params["depth_only"] = True
        params["publish_depth"] = False
        params["publish_points"] = True
        params["point_publish_rate"] = point_publish_rate
        params["voxel_leaf_size"] = voxel_leaf_size

        node = Node(
            package="kinect_ros2",
            executable="kinect_ros2_node",
            name=f"kinect_ros2_{name}",
            namespace=f"kinect_{name}",
            parameters=[params],
            output="screen",
        )
        if launch_order == 0:
            actions.append(node)
        else:
            actions.append(TimerAction(period=launch_order * _STAGGER_S, actions=[node]))

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "cameras",
                default_value="kiri,kanan",
                description="Comma-separated camera names to run on the second mini PC.",
            ),
            DeclareLaunchArgument(
                "point_publish_rate",
                default_value="15.0",
                description="Point cloud publish rate in Hz. 0 means sensor rate.",
            ),
            DeclareLaunchArgument(
                "voxel_leaf_size",
                default_value="0.03",
                description="VoxelGrid leaf size in meters for outgoing point clouds.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
