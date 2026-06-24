import math

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _quat_str(q):
    return [f"{v:.4f}" for v in q]


def _qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def cam_front(pitch_deg, yaw_deg=0, roll_deg=0):
    t = math.radians(pitch_deg)
    s, c = math.sin(t), math.cos(t)
    sq = math.sqrt(1.0 - s)
    q = (-c / (2 * sq), c / (2 * sq), -sq / 2, sq / 2)
    if yaw_deg:
        h = math.radians(yaw_deg) / 2
        q = _qmul((0, 0, math.sin(h), math.cos(h)), q)
    if roll_deg:
        h = math.radians(roll_deg) / 2
        q = _qmul((math.sin(h), 0, 0, math.cos(h)), q)
    return _quat_str(q)


def cam_back(pitch_deg, yaw_deg=0, roll_deg=0):
    t = math.radians(pitch_deg)
    s, c = math.sin(t), math.cos(t)
    sq = math.sqrt(1.0 - s)
    q = (-c / (2 * sq), -c / (2 * sq), sq / 2, sq / 2)
    if yaw_deg:
        h = math.radians(yaw_deg) / 2
        q = _qmul((0, 0, math.sin(h), math.cos(h)), q)
    if roll_deg:
        h = math.radians(-roll_deg) / 2
        q = _qmul((math.sin(h), 0, 0, math.cos(h)), q)
    return _quat_str(q)


def cam_right(pitch_deg=0, yaw_deg=0, roll_deg=0):
    sq = math.sqrt(0.5)
    q = (0.0, sq, -sq, 0.0)
    if pitch_deg:
        h = math.radians(pitch_deg) / 2
        q = _qmul((math.sin(h), 0, 0, math.cos(h)), q)
    if yaw_deg:
        h = math.radians(yaw_deg) / 2
        q = _qmul((0, 0, math.sin(h), math.cos(h)), q)
    if roll_deg:
        h = math.radians(-roll_deg) / 2
        q = _qmul((0, math.sin(h), 0, math.cos(h)), q)
    return _quat_str(q)


def cam_left(pitch_deg=0, yaw_deg=0, roll_deg=0):
    sq = math.sqrt(0.5)
    q = (-sq, 0.0, 0.0, sq)
    if pitch_deg:
        h = math.radians(-pitch_deg) / 2
        q = _qmul((math.sin(h), 0, 0, math.cos(h)), q)
    if yaw_deg:
        h = math.radians(yaw_deg) / 2
        q = _qmul((0, 0, math.sin(h), math.cos(h)), q)
    if roll_deg:
        h = math.radians(roll_deg) / 2
        q = _qmul((0, math.sin(h), 0, math.cos(h)), q)
    return _quat_str(q)


PITCH_FRONT_DEG = 15.4
YAW_FRONT_DEG = 0.5
ROLL_FRONT_DEG = -0.5
PITCH_BACK_DEG = 16
YAW_BACK_DEG = 0.5
ROLL_BACK_DEG = 0.5
PITCH_RIGHT_DEG = 22
YAW_RIGHT_DEG = 0
ROLL_RIGHT_DEG = -0.2
PITCH_LEFT_DEG = 17
YAW_LEFT_DEG = 3.2
ROLL_LEFT_DEG = -0.5


_ALL_CAMERAS = ["depan", "belakang", "kiri", "kanan"]

CAMERA_STATIC_TF_ARGS = {
    "kinect_depan_depth": (
        ["0.17", "0.015", "0.651"]
        + cam_front(PITCH_FRONT_DEG, YAW_FRONT_DEG, ROLL_FRONT_DEG)
        + ["base_link"]
    ),
    "kinect_belakang_depth": (
        ["-0.19", "0.00", "0.653"]
        + cam_back(PITCH_BACK_DEG, YAW_BACK_DEG, ROLL_BACK_DEG)
        + ["base_link"]
    ),
    "kinect_kanan_depth": (
        ["0.02", "-0.305", "0.657"]
        + cam_right(PITCH_RIGHT_DEG, YAW_RIGHT_DEG, ROLL_RIGHT_DEG)
        + ["base_link"]
    ),
    "kinect_kiri_depth": (
        ["-0.01", "0.275", "0.650"]
        + cam_left(PITCH_LEFT_DEG, YAW_LEFT_DEG, ROLL_LEFT_DEG)
        + ["base_link"]
    ),
}


def _as_bool(value):
    return value.strip().lower() in ("true", "1", "yes")


def _static_tf_node(child_frame, tf_args):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"tf_to_{child_frame}",
        arguments=[
            "--x",
            tf_args[0],
            "--y",
            tf_args[1],
            "--z",
            tf_args[2],
            "--qx",
            tf_args[3],
            "--qy",
            tf_args[4],
            "--qz",
            tf_args[5],
            "--qw",
            tf_args[6],
            "--frame-id",
            tf_args[7],
            "--child-frame-id",
            child_frame,
        ],
        output="screen",
    )


def _parse_cameras(value, arg_name):
    names = [c.strip() for c in value.split(",") if c.strip()]
    unknown = [n for n in names if n not in _ALL_CAMERAS]
    if unknown:
        raise ValueError(
            f"Nama kamera {arg_name} tidak dikenal: {unknown}. "
            f"Pilihan yang valid: {_ALL_CAMERAS}"
        )
    return names


def launch_setup(context, *args, **kwargs):
    del args, kwargs

    cameras_str = LaunchConfiguration("cameras").perform(context).strip()
    remote_depth_str = LaunchConfiguration("remote_depth_cameras").perform(context).strip()
    min_required_cameras = int(LaunchConfiguration("min_required_cameras").perform(context))
    cloud_publish_rate = float(LaunchConfiguration("cloud_publish_rate").perform(context))
    depth_voxel_leaf_size = float(LaunchConfiguration("depth_voxel_leaf_size").perform(context))
    merger_voxel_leaf_size = float(LaunchConfiguration("merger_voxel_leaf_size").perform(context))
    sor_enable = _as_bool(LaunchConfiguration("sor_enable").perform(context))
    sync_delay_sec = float(LaunchConfiguration("sync_delay_sec").perform(context))
    sync_tolerance_sec = float(LaunchConfiguration("sync_tolerance_sec").perform(context))
    stale_timeout_sec = float(LaunchConfiguration("stale_timeout_sec").perform(context))
    with_rviz = _as_bool(LaunchConfiguration("rviz").perform(context))
    publish_camera_tf = _as_bool(LaunchConfiguration("publish_camera_tf").perform(context))
    passthrough_enable = _as_bool(LaunchConfiguration("passthrough_enable").perform(context))
    z_min = float(LaunchConfiguration("z_min").perform(context))
    z_max = float(LaunchConfiguration("z_max").perform(context))
    xy_crop_enable = _as_bool(LaunchConfiguration("xy_crop_enable").perform(context))
    xy_radius = float(LaunchConfiguration("xy_radius").perform(context))
    sor_mean_k = int(LaunchConfiguration("sor_mean_k").perform(context))
    sor_std_mul = float(LaunchConfiguration("sor_std_mul").perform(context))

    cameras = _parse_cameras(cameras_str, "cameras") if cameras_str else list(_ALL_CAMERAS)
    remote_depth = _parse_cameras(remote_depth_str, "remote_depth_cameras") if remote_depth_str else []
    remote_depth = [name for name in remote_depth if name in cameras]

    nodes = []

    if publish_camera_tf:
        for child_frame, tf_args in CAMERA_STATIC_TF_ARGS.items():
            nodes.append(_static_tf_node(child_frame, tf_args))

    if remote_depth:
        nodes.append(
            Node(
                package="kinect_ros2",
                executable="depth_to_cloud_node",
                name="depth_to_cloud_remote",
                parameters=[
                    {
                        "camera_names": remote_depth,
                        "min_depth": 0.3,
                        "max_depth": 3.0,
                        "voxel_leaf_size": depth_voxel_leaf_size,
                    }
                ],
                output="screen",
            )
        )

    nodes.append(
        Node(
            package="kinect_ros2",
            executable="cloud_merger_node",
            name="cloud_merger_node",
            parameters=[
                {
                    "target_frame": "base_link",
                    "camera_names": cameras,
                    "publish_rate": cloud_publish_rate,
                    "min_required_cameras": min_required_cameras,
                    "sync_delay_sec": sync_delay_sec,
                    "sync_tolerance_sec": sync_tolerance_sec,
                    "stale_timeout_sec": stale_timeout_sec,
                    "passthrough_enable": passthrough_enable,
                    "z_min": z_min,
                    "z_max": z_max,
                    "xy_crop_enable": xy_crop_enable,
                    "xy_radius": xy_radius,
                    "sor_enable": sor_enable,
                    "sor_mean_k": sor_mean_k,
                    "sor_std_mul": sor_std_mul,
                    "voxel_leaf_size": merger_voxel_leaf_size,
                    "tf_lookup_timeout_sec": 0.1,
                }
            ],
            output="screen",
        )
    )

    if with_rviz:
        rviz_cfg = (
            get_package_share_directory("kinect_ros2")
            + "/rviz/cloud_merger_debug.rviz"
        )
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_cloud_merger_debug",
                output="screen",
                arguments=["-d", rviz_cfg],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "cameras",
                default_value="depan,belakang,kiri,kanan",
                description="Comma-separated camera names: depan, belakang, kiri, kanan. Empty means all.",
            ),
            DeclareLaunchArgument(
                "remote_depth_cameras",
                default_value="",
                description="Cameras received as depth image and converted to /kinect_<name>/points.",
            ),
            DeclareLaunchArgument(
                "min_required_cameras",
                default_value="2",
                description="Minimum valid cameras before /merged_cloud is published. 0 means all selected cameras.",
            ),
            DeclareLaunchArgument(
                "cloud_publish_rate",
                default_value="5",
                description="Cloud merger timer rate; this drives the internal mapping/DOR update rate.",
            ),
            DeclareLaunchArgument(
                "depth_voxel_leaf_size",
                default_value="0.03",
                description="Voxel leaf size for remote depth-to-cloud conversion. 0 disables downsampling.",
            ),
            DeclareLaunchArgument(
                "merger_voxel_leaf_size",
                default_value="0.03",
                description="Voxel leaf size after merged cloud filtering. 0 disables downsampling.",
            ),
            DeclareLaunchArgument(
                "sor_enable",
                default_value="true",
                description="Enable StatisticalOutlierRemoval in the merger. Disable for high-rate debug.",
            ),
            DeclareLaunchArgument(
                "sync_delay_sec",
                default_value="0.20",
                description="Timestamp alignment target delay.",
            ),
            DeclareLaunchArgument(
                "sync_tolerance_sec",
                default_value="0.08",
                description="Allowed timestamp error around the sync target.",
            ),
            DeclareLaunchArgument(
                "stale_timeout_sec",
                default_value="0.30",
                description="Drop camera clouds older than this value.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Launch RViz with base_link fixed frame.",
            ),
            DeclareLaunchArgument(
                "publish_camera_tf",
                default_value="true",
                description="Publish base_link -> kinect_*_depth static TFs from this launch.",
            ),
            DeclareLaunchArgument(
                "passthrough_enable",
                default_value="true",
                description="Enable Z passthrough crop in cloud_merger_node.",
            ),
            DeclareLaunchArgument(
                "z_min",
                default_value="0.05",
                description="Z passthrough min (meters, in target_frame).",
            ),
            DeclareLaunchArgument(
                "z_max",
                default_value="2.0",
                description="Z passthrough max (meters, in target_frame).",
            ),
            DeclareLaunchArgument(
                "xy_crop_enable",
                default_value="true",
                description=(
                    "Enable XY CropBox in cloud_merger_node. Penting untuk DOR "
                    "efektif: buang point di luar reliable Kinect range supaya "
                    "tidak masuk map sebagai ghost obstacle."
                ),
            ),
            DeclareLaunchArgument(
                "xy_radius",
                default_value="3.0",
                description=(
                    "XY CropBox half-extent (meters, in target_frame). "
                    "Best practice: match laser scan range_max supaya DOR "
                    "full coverage tanpa ring uncovered."
                ),
            ),
            DeclareLaunchArgument(
                "sor_mean_k",
                default_value="20",
                description="StatisticalOutlierRemoval mean K.",
            ),
            DeclareLaunchArgument(
                "sor_std_mul",
                default_value="2.0",
                description="StatisticalOutlierRemoval stddev multiplier.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
