import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ── Konfigurasi pointcloud_to_laserscan (scan1–scan5) ────────────────────
# Semua scan dari /merged_cloud, dibagi per sektor angle dalam frame base_link.
# Kinect v1: H=54°. Belakang dibagi scan4+scan5 karena wrap-around di ±π.
# Format: (scan_topic, angle_min, angle_max)
_SCAN_CONFIG = [
    ('scan1', -0.47,  0.47),   # depan        (sumbu +x)
    ('scan2',  1.10,  2.04),   # kiri         (sumbu +y)
    ('scan3', -2.04, -1.10),   # kanan        (sumbu -y)
    ('scan4',  2.67,  3.14),   # belakang — sisi +y
    ('scan5', -3.14, -2.67),   # belakang — sisi -y
]


def launch_setup(context, *args, **kwargs):
    lidarslam_share = get_package_share_directory('lidar_slam_3d')

    rviz_cfg  = os.path.join(lidarslam_share, 'rviz',  'lidarslam_kinect.rviz')
    param_cfg = os.path.join(lidarslam_share, 'param', 'lidarslam_kinect.yaml')

    # ============================================================
    # NEW (febryan_fix): Ambil launch arguments untuk pengujian thesis
    # ============================================================
    enable_dor_str = LaunchConfiguration('enable_dor').perform(context).strip().lower()
    enable_dor = enable_dor_str in ['true', 't', 'yes', 'y', '1']

    trial_label = LaunchConfiguration('trial_label').perform(context).strip()
    if not trial_label:
        trial_label = 'unspecified'

    csv_log_path = LaunchConfiguration('csv_log_path').perform(context).strip()
    if not csv_log_path:
        csv_log_path = os.path.join(os.getcwd(), 'maps', 'slam_experiments_log.csv')
    # ============================================================

    nodes = []

    # ── 1. UDP receiver dari STM32 ───────────────────────────────────────────
    nodes.append(Node(
        package='agv_bridge',
        executable='udp_node',
        name='udp_node',
        output='screen',
    ))

    # ── 2. Wheel odom bridge: /sensor_data → /odom_wheel + odom→base_link TF ─
    nodes.append(Node(
        package='agv_bridge',
        executable='wheel_odom_node',
        name='wheel_odom_node',
        parameters=[{
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'topic': '/odom_wheel',
            'publish_tf': True,
        }],
        output='screen',
    ))

    # ── 3. Robot state publisher — TF: base_link → kinect_* ──────────────────
    robot_desc_pkg = get_package_share_directory('robot_description')
    urdf_path = os.path.join(robot_desc_pkg, 'urdf', 'robot.urdf.xacro')
    nodes.append(Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(
                Command(['xacro ', urdf_path]), value_type=str),
            'use_sim_time': False,
        }],
        output='screen',
    ))

    # ── 4. Pointcloud to LaserScan (scan1–scan5) — untuk DOR ───────────────
    for scan_topic, angle_min, angle_max in _SCAN_CONFIG:
        nodes.append(Node(
            package='lidar_slam_3d',
            executable='pcd_to_laser',
            name=f'pc2scan_{scan_topic}',
            parameters=[{
                'target_frame': 'base_link',
                'transform_tolerance': 0.5,
                'min_height': 0.15,
                'max_height': 1.2,
                'angle_min': angle_min,
                'angle_max': angle_max,
                'angle_increment': 0.01745,   # ~1° resolusi
                'scan_time': 0.2,
                'range_min': 0.3,
                'range_max': 3.0,
                'use_inf': True,
            }],
            remappings=[
                ('cloud_in', '/merged_cloud'),
                ('scan', f'/{scan_topic}'),
            ],
            output='screen',
        ))

    # ── 5. lidar_slam_3d (NDT + odometry initial guess + floor filter + DOR)──
    nodes.append(Node(
        package='lidar_slam_3d',
        executable='lidar_slam_3d',
        name='lidar_slam_3d',
        parameters=[
            param_cfg,
            {
                'base_frame': 'base_link',
                'map_frame': 'map',
                'odom_frame': 'odom',
                'sensor_frame': 'base_link',
                'point_cloud_topic': '/merged_cloud',
                'odom_topic': '/odom_wheel',
                'use_odom': True,
                'laser_topic1': '/scan1',
                'laser_topic2': '/scan2',
                'laser_topic3': '/scan3',
                'laser_topic4': '/scan4',
                'laser_topic5': '/scan5',
                'min_scan_distance': 0.3,
                'enable_floor_filter': False,
                'publish_freq': 0.5,
                'map_save_directory': os.path.join(os.getcwd(), 'maps'),
                'map_save_basename': 'slam_map',
                'map_save_binary_compressed': True,

                # ============================================================
                # NEW (febryan_fix): Parameter pengujian thesis
                # ============================================================
                'enable_dor': enable_dor,
                'csv_log_path': csv_log_path,
                'trial_label': trial_label,
                # ============================================================
            },
        ],
        output='screen',
    ))

    # ── 6. RViz2
    use_rviz = LaunchConfiguration('rviz').perform(context).strip().lower()

    if use_rviz in ['true', 't', 'yes', 'y', '1']:
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            output='screen',
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Launch RViz2'),

        # ============================================================
        # NEW (febryan_fix): Launch arguments untuk pengujian thesis
        # ============================================================
        DeclareLaunchArgument(
            'enable_dor', default_value='true',
            description='Enable DOR module (true/false). Set false untuk kondisi kontrol.'),

        DeclareLaunchArgument(
            'trial_label', default_value='unspecified',
            description='Label trial untuk identifikasi di CSV log, '
                        'format: <SesiID>_<SkenarioCode>_T<TrialNum> '
                        'mis. "S1_M_T3" untuk Sesi 1, Manusia, Trial 3'),

        DeclareLaunchArgument(
            'csv_log_path', default_value='',
            description='Path output CSV log. Kosongkan untuk default '
                        '<cwd>/maps/slam_experiments_log.csv'),
        # ============================================================

        OpaqueFunction(function=launch_setup),
    ])
