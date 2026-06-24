"""
kinect_depan_belakang.launch.py
Launch Kinect v1 cameras, each in its own ROS namespace.

Serial kamera robot (sudah di-hardcode):
  depan    : B00364714507122B
  belakang : A00364A02354122A
  kiri     : B00362716167121B
  kanan    : device_index=0  (K4W, serial selalu 0000000000000000)

Usage examples
--------------
# Default: kamera lokal AGV2 saja (depan,belakang), publish /points 15 Hz,
# tidak publish depth image, dan publish /raspi/system_metrics.
# kiri & kanan diasumsikan dipublish dari AGV1/Raspi via kinect_kiri_kanan.launch.py
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py

# Override eksplisit (mis. semua kamera di satu PC tunggal)
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py cameras:=depan,belakang,kiri,kanan

# Kamera tertentu saja (by nama)
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py cameras:=depan
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py cameras:=depan,belakang,kiri

# Dengan RViz (fixed frame otomatis = kamera pertama)
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py cameras:=kiri rviz:=true

# Dengan voxel size
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py cameras:=depan,kiri voxel_leaf_size:=0.05

# Mode depth sender (untuk PC remote — tidak publish /points)
ros2 launch kinect_ros2 kinect_depan_belakang.launch.py cameras:=kiri,kanan publish_points:=false

Topic layout (contoh cameras:=depan,kiri)
-----------------------------------------
/kinect_depan/points          /kinect_kiri/points
/kinect_depan/image_raw       /kinect_kiri/image_raw
/kinect_depan/depth/image_raw /kinect_kiri/depth/image_raw
"""

import tempfile
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# Seconds between successive Kinect node launches.
# Each Kinect on the same USB 2.0 bus needs its isochronous bandwidth reservation
# to complete (or time out, ~5-7 s) before the next device attempts to open.
_STAGGER_S = 8.0

# Mapping nama kamera -> parameter freenect
# Kanan pakai device_index karena K4W serial-nya selalu 0000000000000000
_CAMERA_MAP = {
    "depan": {"device_serial": "B00364714507122B"},
    "belakang": {"device_serial": "A00364A02354122A"},
    "kiri": {"device_serial": "B00362716167121B"},
    "kanan": {"device_index": 0},
}

_ALL_CAMERAS = list(_CAMERA_MAP.keys())


def _make_rviz_config(fixed_frame: str, cameras: list) -> str:
    """Generate a temporary RViz2 config with the correct fixed frame and
    one PointCloud2 display per camera. Returns the path to the temp file."""

    displays = []
    for name in cameras:
        displays.append({
            "Alpha": 1,
            "Autocompute Intensity Bounds": True,
            "Autocompute Value Bounds": {"Max Value": 10, "Min Value": -10, "Value": True},
            "Axis": "Z",
            "Channel Name": "rgb",
            "Class": "rviz_default_plugins/PointCloud2",
            "Color": "255; 255; 255",
            "Color Transformer": "RGB8",
            "Decay Time": 0,
            "Enabled": True,
            "Invert Rainbow": False,
            "Max Color": "255; 255; 255",
            "Max Intensity": 4096,
            "Min Color": "0; 0; 0",
            "Min Intensity": 0,
            "Name": f"PointCloud2 [{name}]",
            "Position Transformer": "XYZ",
            "Selectable": True,
            "Size (Pixels)": 3,
            "Size (m)": 0.01,
            "Style": "Flat Squares",
            "Topic": {
                "Depth": 5,
                "Durability Policy": "Volatile",
                "Filter size": 10,
                "History Policy": "Keep Last",
                "Reliability Policy": "Best Effort",
                "Value": f"/kinect_{name}/points",
            },
            "Use Fixed Frame": True,
            "Use rainbow": True,
            "Value": True,
        })

    config = {
        "Visualization Manager": {
            "Class": "",
            "Displays": displays,
            "Enabled": True,
            "Global Options": {
                "Background Color": "48; 48; 48",
                "Fixed Frame": fixed_frame,
                "Frame Rate": 30,
            },
            "Name": "root",
            "Tools": [
                {"Class": "rviz_default_plugins/Interact", "Hide Inactive Objects": True},
                {"Class": "rviz_default_plugins/MoveCamera"},
                {"Class": "rviz_default_plugins/Select"},
            ],
            "Transformation": {"Current": {"Class": "rviz_default_plugins/TF"}},
            "Value": True,
            "Views": {
                "Current": {
                    "Class": "rviz_default_plugins/Orbit",
                    "Distance": 5,
                    "Focal Point": {"X": 0, "Y": 0, "Z": 0},
                    "Value": "Orbit (rviz)",
                }
            },
        }
    }

    tmp = tempfile.NamedTemporaryFile(
        mode="w", suffix=".rviz", delete=False, prefix="kinect_depan_belakang_"
    )
    yaml.dump(config, tmp, default_flow_style=False, allow_unicode=True)
    tmp.close()
    return tmp.name


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes")


def launch_setup(context, *args, **kwargs):
    del args, kwargs

    voxel_leaf_size = float(LaunchConfiguration("voxel_leaf_size").perform(context))
    publish_points = _as_bool(LaunchConfiguration("publish_points").perform(context))
    publish_depth = _as_bool(LaunchConfiguration("publish_depth").perform(context))
    point_publish_rate = float(LaunchConfiguration("point_publish_rate").perform(context))
    system_metrics = _as_bool(LaunchConfiguration("system_metrics").perform(context))
    cameras_str = LaunchConfiguration("cameras").perform(context).strip()
    with_rviz = _as_bool(LaunchConfiguration("rviz").perform(context))

    if cameras_str:
        names = [c.strip() for c in cameras_str.split(",") if c.strip()]
        unknown = [n for n in names if n not in _CAMERA_MAP]
        if unknown:
            raise ValueError(
                f"Nama kamera tidak dikenal: {unknown}. "
                f"Pilihan yang valid: {_ALL_CAMERAS}"
            )
    else:
        names = _ALL_CAMERAS

    actions = []
    if system_metrics:
        actions.append(
            Node(
                package="kinect_ros2",
                executable="system_metrics_node",
                name="system_metrics_node",
                output="screen",
            )
        )

    for launch_order, name in enumerate(names):
        params = dict(_CAMERA_MAP[name])
        params["voxel_leaf_size"] = voxel_leaf_size
        params["depth_only"] = True  # hemat bandwidth USB: matikan stream RGB
        params["publish_depth"] = publish_depth
        params["publish_points"] = publish_points
        params["point_publish_rate"] = point_publish_rate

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

    if with_rviz:
        fixed_frame = f"kinect_{names[0]}_depth"
        rviz_cfg = _make_rviz_config(fixed_frame, names)
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_cfg],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                name="cameras",
                default_value="depan,belakang",
                description=(
                    "Comma-separated nama kamera yang ingin dijalankan: "
                    "depan, belakang, kiri, kanan. "
                    "Default = depan,belakang (kamera lokal AGV2). "
                    "kiri & kanan dipublish AGV1 via kinect_kiri_kanan. "
                    "Override eksplisit jika perlu (mis. cameras:=depan,belakang,kiri,kanan)."
                ),
            ),
            DeclareLaunchArgument(
                name="voxel_leaf_size",
                default_value="0.02",
                description="VoxelGrid leaf size in meters (e.g. 0.03=3cm, 0.05=5cm)",
            ),
            DeclareLaunchArgument(
                name="publish_points",
                default_value="true",
                description="Publish /kinect_<name>/points. Set false on remote depth sender PC.",
            ),
            DeclareLaunchArgument(
                name="publish_depth",
                default_value="false",
                description="Publish /kinect_<name>/depth/image_raw and camera_info.",
            ),
            DeclareLaunchArgument(
                name="point_publish_rate",
                default_value="15.0",
                description="Point cloud publish rate in Hz. 0 means sensor rate.",
            ),
            DeclareLaunchArgument(
                name="system_metrics",
                default_value="true",
                description="Run system_metrics_node and publish /raspi/system_metrics.",
            ),
            DeclareLaunchArgument(
                name="rviz",
                default_value="false",
                description="Jalankan RViz2 dengan fixed frame otomatis sesuai kamera pertama.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
