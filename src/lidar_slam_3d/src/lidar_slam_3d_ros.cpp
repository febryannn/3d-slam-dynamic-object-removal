#include "lidar_slam_3d_ros.h"
#include "geo_transform.h"
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <pcl_conversions/pcl_conversions.h>
#include <sstream>
#include <pcl/common/transforms.h>
#include <fstream> // Tambahan untuk menulis file CSV

// Tambahkan macro ini jika di file ini juga error "square"
#ifndef square
#define square(x) ((x)*(x))
#endif

using std::placeholders::_1;
using std::placeholders::_2;

LidarSlam3dRos::LidarSlam3dRos()
: Node("lidar_slam_3d"),
  odom_pose_(Eigen::Matrix4f::Identity()),
  odom_offset_(Eigen::Matrix4f::Identity()),
  odom_roll(0.0),
  odom_pitch(0.0),
  odom_yaw(0.0),
  sensor_pose_(Eigen::Matrix4f::Identity()),
  sensor_roll(0.0),
  sensor_pitch(0.0),
  sensor_yaw(0.0),
  use_odom_(true),
  has_odom_(false),
  map_saved_once_(false)
{
    std::string point_cloud_topic, odom_topic, laser_topic1, laser_topic2, laser_topic3, laser_topic4, laser_topic5;

    this->declare_parameter("base_frame", std::string("base_link"));
    this->declare_parameter("map_frame", std::string("map"));
    this->declare_parameter("odom_frame", std::string("odom"));
    this->declare_parameter("sensor_frame", std::string("camera_link"));
    this->declare_parameter("publish_freq", 0.1);
    this->declare_parameter("point_cloud_topic", std::string("velodyne_points"));
    this->declare_parameter("odom_topic", std::string("odom"));
    this->declare_parameter("laser_topic1", std::string("scan1"));
    this->declare_parameter("laser_topic2", std::string("scan2"));
    this->declare_parameter("laser_topic3", std::string("scan3"));
    this->declare_parameter("laser_topic4", std::string("scan4"));
    this->declare_parameter("laser_topic5", std::string("scan5"));
    this->declare_parameter("min_scan_distance", 2.0);
    this->declare_parameter("enable_floor_filter", true);
    this->declare_parameter("use_odom", true);
    this->declare_parameter("map_save_directory", std::string("maps"));
    this->declare_parameter("map_save_basename", std::string("slam_map"));
    this->declare_parameter("map_save_binary_compressed", true);

    // ============================================================
    // NEW (febryan_fix): Parameter untuk pengujian thesis Bab 4
    // ============================================================
    // enable_dor: toggle DOR module untuk eksperimen ON/OFF
    // csv_log_path: path output CSV log (sebelumnya hardcoded)
    // trial_label: label trial untuk identifikasi di CSV (mis. "S1_M_T3")
    // ============================================================
    this->declare_parameter("enable_dor", true);
    this->declare_parameter("csv_log_path", std::string("maps/slam_experiments_log.csv"));
    this->declare_parameter("trial_label", std::string("unspecified"));

    this->get_parameter("base_frame", base_frame_);
    this->get_parameter("map_frame", map_frame_);
    this->get_parameter("odom_frame", odom_frame_);
    this->get_parameter("sensor_frame", sensor_frame_);
    this->get_parameter("publish_freq", publish_freq_);
    this->get_parameter("point_cloud_topic", point_cloud_topic);
    this->get_parameter("odom_topic", odom_topic);
    this->get_parameter("laser_topic1", laser_topic1);
    this->get_parameter("laser_topic2", laser_topic2);
    this->get_parameter("laser_topic3", laser_topic3);
    this->get_parameter("laser_topic4", laser_topic4);
    this->get_parameter("laser_topic5", laser_topic5);
    this->get_parameter("min_scan_distance", min_scan_distance_);
    this->get_parameter("enable_floor_filter", enable_floor_filter_);
    this->get_parameter("use_odom", use_odom_);
    this->get_parameter("map_save_directory", map_save_directory_);
    this->get_parameter("map_save_basename", map_save_basename_);
    this->get_parameter("map_save_binary_compressed", map_save_binary_compressed_);

    // ============================================================
    // NEW (febryan_fix): Ambil dan apply parameter baru
    // ============================================================
    bool enable_dor;
    this->get_parameter("enable_dor", enable_dor);
    this->get_parameter("csv_log_path", csv_log_path_);
    this->get_parameter("trial_label", trial_label_);

    map_builder_.setEnableDOR(enable_dor);

    RCLCPP_INFO(this->get_logger(),
        "============================================================");
    RCLCPP_INFO(this->get_logger(),
        "  DOR mode    : %s", enable_dor ? "ENABLED" : "DISABLED");
    RCLCPP_INFO(this->get_logger(),
        "  Trial label : %s", trial_label_.c_str());
    RCLCPP_INFO(this->get_logger(),
        "  CSV log     : %s", csv_log_path_.c_str());
    RCLCPP_INFO(this->get_logger(),
        "============================================================");

    map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", rclcpp::QoS(1).transient_local());
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("path", rclcpp::QoS(1).transient_local());
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", rclcpp::QoS(1).transient_local());
    filtered_point_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("filtered_point_cloud", rclcpp::QoS(1).transient_local());
    floor_points_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("floor_points", rclcpp::QoS(1).transient_local());
    constraint_list_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("constraint_list", rclcpp::QoS(1).transient_local());

    point_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        point_cloud_topic, 10, std::bind(&LidarSlam3dRos::pointCloudCallback, this, _1));
    if (use_odom_) {
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 10, std::bind(&LidarSlam3dRos::odomCallback, this, _1));
    }

    laser_sub_1 = this->create_subscription<sensor_msgs::msg::LaserScan>(
        laser_topic1, 10, std::bind(&LidarSlam3dRos::laserCallback1, this, _1));
    laser_sub_2 = this->create_subscription<sensor_msgs::msg::LaserScan>(
        laser_topic2, 10, std::bind(&LidarSlam3dRos::laserCallback2, this, _1));
    laser_sub_3 = this->create_subscription<sensor_msgs::msg::LaserScan>(
        laser_topic3, 10, std::bind(&LidarSlam3dRos::laserCallback3, this, _1));
    laser_sub_4 = this->create_subscription<sensor_msgs::msg::LaserScan>(
        laser_topic4, 10, std::bind(&LidarSlam3dRos::laserCallback4, this, _1));
    laser_sub_5 = this->create_subscription<sensor_msgs::msg::LaserScan>(
        laser_topic5, 10, std::bind(&LidarSlam3dRos::laserCallback5, this, _1));

    save_map_srv_ = this->create_service<std_srvs::srv::Trigger>(
        "/save_map", std::bind(&LidarSlam3dRos::saveMapCallback, this, _1, _2));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    publish_thread_.reset(new std::thread(std::bind(&LidarSlam3dRos::publishLoop, this)));
}

void LidarSlam3dRos::saveMapCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    (void)request;

    if (map_saved_once_) {
        response->success = false;
        response->message = "Map untuk trial ini sudah pernah disimpan. Service kedua ditolak agar data tidak double.";
        RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        return;
    }

    namespace fs = std::filesystem;

    fs::path output_dir(map_save_directory_);
    try {
        if (output_dir.empty()) {
            output_dir = fs::path("maps");
        }

        fs::create_directories(output_dir);
        if (!fs::is_directory(output_dir)) {
            response->success = false;
            response->message = "path tujuan bukan direktori: " + output_dir.string();
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            return;
        }
    } catch (const std::exception& ex) {
        response->success = false;
        response->message = "gagal menyiapkan direktori map: " + std::string(ex.what());
        RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
        return;
    }

    const auto now = std::chrono::system_clock::now();
    const std::time_t now_time = std::chrono::system_clock::to_time_t(now);
    std::tm local_time{};
#if defined(_WIN32)
    localtime_s(&local_time, &now_time);
#else
    localtime_r(&now_time, &local_time);
#endif

    const std::string dor_mode_str = map_builder_.getEnableDOR() ? "ON" : "OFF";

    auto sanitize_filename = [](std::string s) {
        for (char &c : s) {
            if (c == ' ' || c == '/' || c == '\\' || c == ':' || c == ',' || c == ';') {
                c = '_';
            }
        }
        if (s.empty()) {
            s = "unspecified";
        }
        return s;
    };

    const std::string safe_trial_label = sanitize_filename(trial_label_);

    std::ostringstream filename;
    filename << map_save_basename_
             << "_DOR_" << dor_mode_str
             << "_" << safe_trial_label
             << "_" << std::put_time(&local_time, "%Y%m%d_%H%M%S")
             << ".pcd";

    const fs::path output_path = output_dir / filename.str();

    // Cegah data double lintas launch:
    // Jika kombinasi Trial_Label + DOR_Mode sudah ada di CSV, service ditolak.
    auto csvAlreadyHasTrial = [](const std::string& csv_path,
                                 const std::string& trial_label,
                                 const std::string& dor_mode) -> bool {
        std::ifstream in(csv_path);
        if (!in.is_open()) {
            return false;
        }

        std::string line;
        bool first_line = true;
        while (std::getline(in, line)) {
            if (first_line) {
                first_line = false;
                continue;
            }

            std::stringstream ss(line);
            std::string timestamp, trial, mode;
            std::getline(ss, timestamp, ',');
            std::getline(ss, trial, ',');
            std::getline(ss, mode, ',');

            if (trial == trial_label && mode == dor_mode) {
                return true;
            }
        }
        return false;
    };

    if (csvAlreadyHasTrial(csv_log_path_, safe_trial_label, dor_mode_str)) {
        response->success = false;
        response->message = "Data trial " + safe_trial_label + " dengan DOR " + dor_mode_str +
                            " sudah ada di CSV. Gunakan label lain atau hapus baris lama jika ingin mengulang.";
        RCLCPP_WARN(this->get_logger(), "%s", response->message.c_str());
        return;
    }

    std::size_t point_count = 0;
    std::string error_message;

    // NEW: aktifkan SOR cleanup untuk kualitas visual lebih baik
    const bool apply_sor = true;
    const bool saved = map_builder_.saveMap(
        output_path.string(), map_save_binary_compressed_, point_count, error_message, apply_sor);

    response->success = saved;
    if (saved) {
        map_saved_once_ = true;

        // Ambil statistik DOR untuk dimasukkan ke response
        const long long dor_total = map_builder_.getDORTotalRemoved();
        const long long dor_cycles = map_builder_.getDORCycleCount();
        const double dor_avg = (dor_cycles > 0)
            ? static_cast<double>(dor_total) / static_cast<double>(dor_cycles)
            : 0.0;

        // ==========================================
        // MODIFIED (febryan_fix): Path CSV dari parameter ROS
        // dan tambah kolom untuk pengujian thesis
        // ==========================================
        std::string csv_file_path = csv_log_path_;

        // Pastikan direktori parent ada
        namespace fs = std::filesystem;
        try {
            fs::path csv_path(csv_file_path);
            if (csv_path.has_parent_path()) {
                fs::create_directories(csv_path.parent_path());
            }
        } catch (...) {
            // Lanjut saja, write akan gagal nanti kalau benar bermasalah
        }

        // Cek apakah file CSV sudah ada (untuk menentukan apakah perlu menulis Header)
        std::ifstream check_file(csv_file_path);
        bool write_header = !check_file.is_open();
        if (!write_header) {
            check_file.close();
        }

        // Buka file CSV dengan mode "app" (Append / Tambah di baris bawah)
        std::ofstream csv_file(csv_file_path, std::ios::app);
        if (csv_file.is_open()) {
            // Tulis header kolom jika ini file baru — kolom diperluas untuk pengujian thesis
            if (write_header) {
                csv_file << "Timestamp,Trial_Label,DOR_Mode,Map_File,"
                         << "Total_Points,DOR_Removed,DOR_Cycles,Avg_DOR_per_Cycle\n";
            }

            // Tulis data ke dalam CSV (pisahkan dengan koma)
            csv_file << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S") << ","
                     << safe_trial_label << ","
                     << dor_mode_str << ","
                     << output_path.string() << ","
                     << point_count << ","
                     << dor_total << ","
                     << dor_cycles << ","
                     << std::fixed << std::setprecision(2) << dor_avg << "\n";

            csv_file.close();

            RCLCPP_INFO(this->get_logger(),
                "Trial log appended to CSV: %s [trial=%s, DOR=%s]",
                csv_file_path.c_str(), safe_trial_label.c_str(), dor_mode_str.c_str());
        } else {
            RCLCPP_WARN(this->get_logger(),
                "Gagal membuka file CSV log: %s", csv_file_path.c_str());
        }
        // ==========================================

        std::ostringstream message;
        message << "map tersimpan: " << output_path.string()
                << " | points: " << point_count
                << " | DOR removed: " << dor_total << " pts"
                << " | DOR cycles: " << dor_cycles
                << " | avg/cycle: " << std::fixed << std::setprecision(2) << dor_avg;
        response->message = message.str();
        RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
    } else {
        response->message = "gagal menyimpan map: " + error_message;
        RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
    }
}

LidarSlam3dRos::dual_pose LidarSlam3dRos::getPose(const Eigen::Matrix4f& T)
{
    dual_pose dual_pose_;
    Eigen::Matrix4f robot_pose_;

    robot_pose_ = T*odom_pose_.inverse();

    Eigen::Matrix4f pose_temp;
    pose_temp = robot_pose_;
    tf2::Matrix3x3 data_R;
    double data_roll, data_pitch, data_yaw;
    data_R.setValue(pose_temp(0, 0), pose_temp(0, 1), pose_temp(0, 2),
               pose_temp(1, 0), pose_temp(1, 1), pose_temp(1, 2),
            pose_temp(2, 0), pose_temp(2, 1), pose_temp(2, 2));
    data_R.getRPY(data_roll, data_pitch, data_yaw);
    Eigen::AngleAxisf data_rotation (data_yaw, Eigen::Vector3f::UnitZ ());
    Eigen::Translation3f data_translation (pose_temp(0,3), pose_temp(1,3), 0);
    robot_pose_ = (data_translation * data_rotation).matrix ();

    odom_offset_ = robot_pose_;

    Vector6f pose;
    tf2::Matrix3x3 R;
    double roll, pitch, yaw;

    pose(0) = robot_pose_(0, 3);
    pose(1) = robot_pose_(1, 3);
    pose(2) = robot_pose_(2, 3);
    R.setValue(robot_pose_(0, 0), robot_pose_(0, 1), robot_pose_(0, 2),
               robot_pose_(1, 0), robot_pose_(1, 1), robot_pose_(1, 2),
               robot_pose_(2, 0), robot_pose_(2, 1), robot_pose_(2, 2));
    R.getRPY(roll, pitch, yaw);
    pose(3) = roll;
    pose(4) = pitch;
    pose(5) = yaw;

    dual_pose_.offset_pose = pose;

    pose(0) = T(0, 3);
    pose(1) = T(1, 3);
    pose(2) = T(2, 3);
    R.setValue(T(0, 0), T(0, 1), T(0, 2),
               T(1, 0), T(1, 1), T(1, 2),
               T(2, 0), T(2, 1), T(2, 2));
    R.getRPY(roll, pitch, yaw);
    pose(3) = roll;
    pose(4) = pitch;
    pose(5) = yaw;

    dual_pose_.robot_pose = pose;

    return dual_pose_;
}

void LidarSlam3dRos::pointCloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr point_cloud_msg)
{
    geometry_msgs::msg::TransformStamped transformStamped;
    try{
        transformStamped = tf_buffer_->lookupTransform(base_frame_, sensor_frame_, tf2::TimePointZero);

        Eigen::Translation3f sensor_translation(transformStamped.transform.translation.x, transformStamped.transform.translation.y, transformStamped.transform.translation.z);
        tf2::Quaternion q_sensor;
        tf2::fromMsg(transformStamped.transform.rotation, q_sensor);
        tf2::Matrix3x3 m_sensor(q_sensor);
        m_sensor.getRPY(sensor_roll,sensor_pitch,sensor_yaw);
        Eigen::AngleAxisf sensor_rotation (sensor_yaw, Eigen::Vector3f::UnitZ ());
        sensor_pose_ = (sensor_translation * sensor_rotation).matrix ();
    }
    catch (tf2::TransformException &ex) {
        RCLCPP_WARN(this->get_logger(), "%s", ex.what());
        return;
    }

    if (!updateOdomPoseForStamp(rclcpp::Time(point_cloud_msg->header.stamp))) {
        return;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr point_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(*point_cloud_msg, *point_cloud);

    pcl::PointCloud<pcl::PointXYZI>::Ptr clipped_point_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    for(const pcl::PointXYZI& point: point_cloud->points) {
        double r = sqrt(square(point.x) + square(point.y));
        if (r > min_scan_distance_) {
            clipped_point_cloud->push_back(point);
        }
    }

    pcl::transformPointCloud(*clipped_point_cloud, *clipped_point_cloud, sensor_pose_);

    if(enable_floor_filter_) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_point_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::PointCloud<pcl::PointXYZI>::Ptr floor_point_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        floor_filter_.filter(clipped_point_cloud, filtered_point_cloud, floor_point_cloud);
        map_builder_.addPointCloud(filtered_point_cloud, odom_pose_, odom_offset_, laser_xyz1, laser_xyz2, laser_xyz3, laser_xyz4, laser_xyz5);

        sensor_msgs::msg::PointCloud2 floor_cloud_msg;
        pcl::toROSMsg(*floor_point_cloud, floor_cloud_msg);
        floor_cloud_msg.header.stamp = this->now();
        floor_cloud_msg.header.frame_id = point_cloud_msg->header.frame_id;
        floor_points_pub_->publish(floor_cloud_msg);

        sensor_msgs::msg::PointCloud2 filtered_cloud_msg;
        pcl::toROSMsg(*filtered_point_cloud, filtered_cloud_msg);
        filtered_cloud_msg.header.stamp = this->now();
        filtered_cloud_msg.header.frame_id = point_cloud_msg->header.frame_id;
        filtered_point_cloud_pub_->publish(filtered_cloud_msg);
    }
    else {
        map_builder_.addPointCloud(clipped_point_cloud, odom_pose_, odom_offset_, laser_xyz1, laser_xyz2, laser_xyz3, laser_xyz4, laser_xyz5);
    }

    dual_pose pose = getPose(map_builder_.getTransformation());
    publishPose(pose.robot_pose, point_cloud_msg->header.stamp);
    publishTf(pose.offset_pose, point_cloud_msg->header.stamp);
    publishPath(pose.robot_pose, point_cloud_msg->header.stamp);
}

bool LidarSlam3dRos::updateOdomPoseForStamp(const rclcpp::Time& stamp)
{
    if (!use_odom_) {
        odom_pose_ = Eigen::Matrix4f::Identity();
        has_odom_ = true;
        return true;
    }

    try {
        geometry_msgs::msg::TransformStamped odom_tf =
            tf_buffer_->lookupTransform(
                odom_frame_, base_frame_, stamp,
                rclcpp::Duration::from_seconds(0.05));

        const auto& tr = odom_tf.transform.translation;
        const auto& rot = odom_tf.transform.rotation;
        if (!std::isfinite(tr.x) || !std::isfinite(tr.y) || !std::isfinite(tr.z) ||
            !std::isfinite(rot.x) || !std::isfinite(rot.y) ||
            !std::isfinite(rot.z) || !std::isfinite(rot.w)) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "TF odom tidak finite, cloud dilewati");
            return false;
        }

        Eigen::Translation3f odom_translation(tr.x, tr.y, tr.z);
        tf2::Quaternion q;
        tf2::fromMsg(rot, q);
        tf2::Matrix3x3 m(q);
        m.getRPY(odom_roll, odom_pitch, odom_yaw);
        Eigen::AngleAxisf odom_rotation(odom_yaw, Eigen::Vector3f::UnitZ());
        odom_pose_ = (odom_translation * odom_rotation).matrix();
        has_odom_ = true;
        return true;
    } catch (const tf2::TransformException& ex) {
        if (!has_odom_) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "Menunggu TF %s -> %s sebelum update SLAM: %s",
                odom_frame_.c_str(), base_frame_.c_str(), ex.what());
            return false;
        }

        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "TF %s -> %s pada stamp cloud tidak tersedia, fallback ke odom terakhir: %s",
            odom_frame_.c_str(), base_frame_.c_str(), ex.what());
        return true;
    }
}

void LidarSlam3dRos::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom_msg)
{
    const auto& p = odom_msg->pose.pose.position;
    const auto& o = odom_msg->pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(o.x) || !std::isfinite(o.y) ||
        !std::isfinite(o.z) || !std::isfinite(o.w)) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Odometry tidak finite, pesan /odom dilewati");
        return;
    }

    Eigen::Translation3f odom_translation(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z);
    tf2::Quaternion q;
    tf2::fromMsg(odom_msg->pose.pose.orientation, q);
    tf2::Matrix3x3 m(q);
    m.getRPY(odom_roll,odom_pitch,odom_yaw);
    Eigen::AngleAxisf odom_rotation (odom_yaw, Eigen::Vector3f::UnitZ ());
    odom_pose_ = (odom_translation * odom_rotation).matrix ();
    has_odom_ = true;
}

void LidarSlam3dRos::laserCallback1(const sensor_msgs::msg::LaserScan::SharedPtr laser_msg)
{
    rclcpp::Time scan_end_time = rclcpp::Time(laser_msg->header.stamp) +
        rclcpp::Duration::from_seconds(laser_msg->ranges.size() * laser_msg->time_increment);

    if(!tf_buffer_->canTransform(
            map_frame_,
            laser_msg->header.frame_id,
            scan_end_time,
            rclcpp::Duration::from_seconds(1.0))){
        return;
    }

    sensor_msgs::msg::PointCloud2 laser_cloud;
    projector_laser.transformLaserScanToPointCloud(map_frame_, *laser_msg, laser_cloud, *tf_buffer_);

    pcl::PCLPointCloud2 laser_pc2;
    pcl_conversions::toPCL(laser_cloud, laser_pc2);
    pcl::fromPCLPointCloud2(laser_pc2, laser_xyz1);
    // Bug #2: buang titik inf/nan dari scan use_inf:true
    { pcl::PointCloud<pcl::PointXYZ> c; c.reserve(laser_xyz1.size());
      for (const auto& p : laser_xyz1.points)
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) c.push_back(p);
      laser_xyz1 = std::move(c); }
}

void LidarSlam3dRos::laserCallback2(const sensor_msgs::msg::LaserScan::SharedPtr laser_msg)
{
    rclcpp::Time scan_end_time = rclcpp::Time(laser_msg->header.stamp) +
        rclcpp::Duration::from_seconds(laser_msg->ranges.size() * laser_msg->time_increment);

    if(!tf_buffer_->canTransform(
            map_frame_,
            laser_msg->header.frame_id,
            scan_end_time,
            rclcpp::Duration::from_seconds(1.0))){
        return;
    }

    sensor_msgs::msg::PointCloud2 laser_cloud;
    projector_laser.transformLaserScanToPointCloud(map_frame_, *laser_msg, laser_cloud, *tf_buffer_);

    pcl::PCLPointCloud2 laser_pc2;
    pcl_conversions::toPCL(laser_cloud, laser_pc2);
    pcl::fromPCLPointCloud2(laser_pc2, laser_xyz2);
    { pcl::PointCloud<pcl::PointXYZ> c; c.reserve(laser_xyz2.size());
      for (const auto& p : laser_xyz2.points)
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) c.push_back(p);
      laser_xyz2 = std::move(c); }
}

void LidarSlam3dRos::laserCallback3(const sensor_msgs::msg::LaserScan::SharedPtr laser_msg)
{
    rclcpp::Time scan_end_time = rclcpp::Time(laser_msg->header.stamp) +
        rclcpp::Duration::from_seconds(laser_msg->ranges.size() * laser_msg->time_increment);

    if(!tf_buffer_->canTransform(
            map_frame_,
            laser_msg->header.frame_id,
            scan_end_time,
            rclcpp::Duration::from_seconds(1.0))){
        return;
    }

    sensor_msgs::msg::PointCloud2 laser_cloud;
    projector_laser.transformLaserScanToPointCloud(map_frame_, *laser_msg, laser_cloud, *tf_buffer_);

    pcl::PCLPointCloud2 laser_pc2;
    pcl_conversions::toPCL(laser_cloud, laser_pc2);
    pcl::fromPCLPointCloud2(laser_pc2, laser_xyz3);
    { pcl::PointCloud<pcl::PointXYZ> c; c.reserve(laser_xyz3.size());
      for (const auto& p : laser_xyz3.points)
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) c.push_back(p);
      laser_xyz3 = std::move(c); }
}

void LidarSlam3dRos::laserCallback4(const sensor_msgs::msg::LaserScan::SharedPtr laser_msg)
{
    rclcpp::Time scan_end_time = rclcpp::Time(laser_msg->header.stamp) +
        rclcpp::Duration::from_seconds(laser_msg->ranges.size() * laser_msg->time_increment);

    if(!tf_buffer_->canTransform(
            map_frame_,
            laser_msg->header.frame_id,
            scan_end_time,
            rclcpp::Duration::from_seconds(1.0))){
        return;
    }

    sensor_msgs::msg::PointCloud2 laser_cloud;
    projector_laser.transformLaserScanToPointCloud(map_frame_, *laser_msg, laser_cloud, *tf_buffer_);

    pcl::PCLPointCloud2 laser_pc2;
    pcl_conversions::toPCL(laser_cloud, laser_pc2);
    pcl::fromPCLPointCloud2(laser_pc2, laser_xyz4);
    { pcl::PointCloud<pcl::PointXYZ> c; c.reserve(laser_xyz4.size());
      for (const auto& p : laser_xyz4.points)
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) c.push_back(p);
      laser_xyz4 = std::move(c); }
}

void LidarSlam3dRos::laserCallback5(const sensor_msgs::msg::LaserScan::SharedPtr laser_msg)
{
    rclcpp::Time scan_end_time = rclcpp::Time(laser_msg->header.stamp) +
        rclcpp::Duration::from_seconds(laser_msg->ranges.size() * laser_msg->time_increment);

    if(!tf_buffer_->canTransform(
            map_frame_,
            laser_msg->header.frame_id,
            scan_end_time,
            rclcpp::Duration::from_seconds(1.0))){
        return;
    }

    sensor_msgs::msg::PointCloud2 laser_cloud;
    projector_laser.transformLaserScanToPointCloud(map_frame_, *laser_msg, laser_cloud, *tf_buffer_);

    pcl::PCLPointCloud2 laser_pc2;
    pcl_conversions::toPCL(laser_cloud, laser_pc2);
    pcl::fromPCLPointCloud2(laser_pc2, laser_xyz5);
    { pcl::PointCloud<pcl::PointXYZ> c; c.reserve(laser_xyz5.size());
      for (const auto& p : laser_xyz5.points)
          if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) c.push_back(p);
      laser_xyz5 = std::move(c); }
}


void LidarSlam3dRos::publishPose(const Vector6f& pose, const rclcpp::Time& t)
{
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = t;
    pose_msg.header.frame_id = map_frame_;
    pose_msg.pose.position.x = pose(0);
    pose_msg.pose.position.y = pose(1);
    pose_msg.pose.position.z = pose(2);
    tf2::Quaternion q;
    q.setRPY(pose(3), pose(4), pose(5));
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();

    pose_pub_->publish(pose_msg);
}

void LidarSlam3dRos::publishPath(const Vector6f& pose, const rclcpp::Time& t)
{
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = t;
    pose_msg.header.frame_id = map_frame_;
    pose_msg.pose.position.x = pose(0);
    pose_msg.pose.position.y = pose(1);
    pose_msg.pose.position.z = pose(2);

    tf2::Quaternion q;
    q.setRPY(pose(3), pose(4), pose(5));
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();

    path_msg_.poses.push_back(pose_msg);

    path_msg_.header.stamp = t;
    path_msg_.header.frame_id = map_frame_;
    path_pub_->publish(path_msg_);
}

void LidarSlam3dRos::publishTf(const Vector6f& pose, const rclcpp::Time& t)
{
    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header.stamp = t;
    transform_stamped.header.frame_id = map_frame_;
    transform_stamped.child_frame_id = odom_frame_;
    transform_stamped.transform.translation.x = pose(0);
    transform_stamped.transform.translation.y = pose(1);
    transform_stamped.transform.translation.z = pose(2);
    tf2::Quaternion q;
    q.setRPY(pose(3), pose(4), pose(5));
    transform_stamped.transform.rotation.x = q.x();
    transform_stamped.transform.rotation.y = q.y();
    transform_stamped.transform.rotation.z = q.z();
    transform_stamped.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(transform_stamped);
}

void LidarSlam3dRos::publishMap()
{
    sensor_msgs::msg::PointCloud2 map_msg;

    map_builder_.getMap(map_msg);
    map_msg.header.stamp = this->now();
    map_msg.header.frame_id = map_frame_;
    map_pub_->publish(map_msg);
}

void LidarSlam3dRos::publishConstraintList()
{
    std::vector<Eigen::Vector3d> graph_nodes;
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> graph_edges;

    map_builder_.getPoseGraph(graph_nodes, graph_edges);

    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = map_frame_;
    marker.header.stamp = this->now();
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.pose.position.x = 0.0;
    marker.pose.position.y = 0.0;
    marker.pose.position.z = 0.0;
    marker.scale.x = 0.15;
    marker.scale.y = 0.15;
    marker.scale.z = 0.15;
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
    marker.color.a = 1.0;
    marker.lifetime = rclcpp::Duration::from_seconds(0);

    visualization_msgs::msg::Marker edge;
    edge.header.frame_id = map_frame_;
    edge.header.stamp = this->now();
    edge.action = visualization_msgs::msg::Marker::ADD;
    edge.id = 0;
    edge.type = visualization_msgs::msg::Marker::LINE_STRIP;
    edge.scale.x = 0.1;
    edge.scale.y = 0.1;
    edge.scale.z = 0.1;
    edge.color.r = 0.0;
    edge.color.g = 1.0;
    edge.color.b = 0.0;
    edge.color.a = 1.0;

    int id = 0;
    for (size_t i = 0; i < graph_nodes.size(); ++i) {
        marker.id = id;
        marker.pose.position.x = graph_nodes[i](0);
        marker.pose.position.y = graph_nodes[i](1);
        marker.pose.position.z = graph_nodes[i](2);
        marker.pose.orientation.x = 0.0;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 1.0;
        marker_array.markers.push_back(visualization_msgs::msg::Marker(marker));
        id++;
    }

    for (size_t i = 0; i < graph_edges.size(); ++i) {
        edge.points.clear();
        geometry_msgs::msg::Point p;
        p.x = graph_edges[i].first(0);
        p.y = graph_edges[i].first(1);
        p.z = graph_edges[i].first(2);
        edge.points.push_back(p);
        p.x = graph_edges[i].second(0);
        p.y = graph_edges[i].second(1);
        p.z = graph_edges[i].second(2);
        edge.points.push_back(p);
        edge.id = id;
        edge.pose.orientation.x = 0.0;
        edge.pose.orientation.y = 0.0;
        edge.pose.orientation.z = 0.0;
        edge.pose.orientation.w = 1.0;
        marker_array.markers.push_back(visualization_msgs::msg::Marker(edge));
        id++;
    }

    constraint_list_pub_->publish(marker_array);
}

void LidarSlam3dRos::publishLoop()
{
    rclcpp::Rate rate(publish_freq_);

    while (rclcpp::ok()) {
        publishMap();
        publishConstraintList();
        rate.sleep();
    }
}
