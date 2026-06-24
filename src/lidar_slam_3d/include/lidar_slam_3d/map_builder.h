#ifndef MAP_BUILDER_H
#define MAP_BUILDER_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/icp.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/io/pcd_io.h>
#include <g2o/core/sparse_optimizer.h>
#include <g2o/types/slam3d/vertex_se3.h>
#include <g2o/types/slam3d/edge_se3.h>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include "math_func.h"
#include "key_frame.h"
#include <cmath>

namespace lidar_slam_3d
{

class MapBuilder
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    MapBuilder();

    void addPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& point_cloud,
                       Eigen::Matrix4f odom_pose, Eigen::Matrix4f odom_offset,
                       pcl::PointCloud<pcl::PointXYZ> laser_cloud1,
                       pcl::PointCloud<pcl::PointXYZ> laser_cloud2,
                       pcl::PointCloud<pcl::PointXYZ> laser_cloud3,
                       pcl::PointCloud<pcl::PointXYZ> laser_cloud4,
                       pcl::PointCloud<pcl::PointXYZ> laser_cloud5);

    Eigen::Matrix4f getTransformation()
    {
        return pose_;
    }

    void getMap(sensor_msgs::msg::PointCloud2& map_msg)
    {
        std::unique_lock<std::mutex> locker(map_mutex_);
        pcl::toROSMsg(map_, map_msg);
    }

    void getPoseGraph(std::vector<Eigen::Vector3d>& nodes,
                      std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& edges);

    bool saveMap(const std::string& file_path, bool binary_compressed,
                 std::size_t& point_count, std::string& error_message,
                 bool apply_sor_filter = false) const;

    // Fungsi untuk membaca statistik DOR
    long long getDORTotalRemoved() const { return dor_total_removed_; }
    long long getDORCycleCount() const { return dor_cycle_count_; }
    void resetDORStats() {
        dor_total_removed_ = 0;
        dor_cycle_count_ = 0;
    }

    // ============================================================
    // NEW (febryan_fix): DOR ON/OFF toggle untuk pengujian thesis
    // ============================================================
    // Tujuan: memungkinkan perbandingan map quality dengan vs tanpa
    // modul DOR sebagai bukti efektivitas pada Bab 4.
    void setEnableDOR(bool enable) { enable_dor_ = enable; }
    bool getEnableDOR() const { return enable_dor_; }
    // ============================================================

private:
    void downSample(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                    pcl::PointCloud<pcl::PointXYZI>::Ptr& sampled_cloud);

    pcl::PointCloud<pcl::PointXYZI> map_;
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> submap_;
    pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt_;

    Eigen::Matrix4f pose_;
    Eigen::Matrix4f last_update_pose_;
    float voxel_grid_leaf_size_;
    float map_update_distance_;
    int submap_size_;
    int sequence_num_;
    bool first_point_cloud_;

    g2o::SparseOptimizer optimizer_;

    mutable std::mutex map_mutex_;

    // Variabel untuk menyimpan perhitungan titik yang dihapus
    long long dor_total_removed_;
    long long dor_cycle_count_;

    // NEW (febryan_fix): flag aktivasi DOR (default ON)
    bool enable_dor_ = true;
};

} // namespace lidar_slam_3d

#endif // MAP_BUILDER_H
