#include "map_builder.h"
#include <g2o/types/slam3d/vertex_se3.h>
#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/solvers/cholmod/linear_solver_cholmod.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <exception>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/rclcpp.hpp>

#define square(x) ((x)*(x))

namespace lidar_slam_3d
{

typedef g2o::BlockSolver<g2o::BlockSolverTraits<-1, -1>> SlamBlockSolver;
typedef g2o::LinearSolverCholmod<SlamBlockSolver::PoseMatrixType> SlamLinearSolver;

MapBuilder::MapBuilder() :
    first_point_cloud_(true), sequence_num_(0),
    pose_(Eigen::Matrix4f::Identity()), last_update_pose_(Eigen::Matrix4f::Identity()),
    submap_size_(20), voxel_grid_leaf_size_(0.03), map_update_distance_(0.01),
    dor_total_removed_(0), dor_cycle_count_(0),
    enable_dor_(true)    // NEW (febryan_fix): default ON, dapat dimatikan via setEnableDOR()
{
    ndt_.setTransformationEpsilon(0.0001);
    ndt_.setStepSize(0.01);
    ndt_.setResolution(0.1);
    ndt_.setMaximumIterations(50);

    SlamBlockSolver::LinearSolverType* linear_solver = new SlamLinearSolver;
    SlamBlockSolver* solver_ptr = new SlamBlockSolver(std::unique_ptr<SlamBlockSolver::LinearSolverType> (linear_solver));
    g2o::OptimizationAlgorithmLevenberg* solver = new g2o::OptimizationAlgorithmLevenberg(std::unique_ptr<SlamBlockSolver> (solver_ptr));

    optimizer_.setAlgorithm(solver);
    optimizer_.setVerbose(false);
}

bool MapBuilder::saveMap(const std::string& file_path, bool binary_compressed,
                         std::size_t& point_count, std::string& error_message,
                         bool apply_sor_filter) const
{
    pcl::PointCloud<pcl::PointXYZI> map_snapshot;
    {
        std::unique_lock<std::mutex> locker(map_mutex_);
        map_snapshot = map_;
    }

    point_count = map_snapshot.size();
    if (map_snapshot.empty()) {
        error_message = "map masih kosong, belum ada point cloud SLAM yang tersimpan";
        return false;
    }

    if (apply_sor_filter && map_snapshot.size() > 100) {
        size_t size_before_sor = map_snapshot.size();

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ptr(
            new pcl::PointCloud<pcl::PointXYZI>(map_snapshot));
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_filtered(
            new pcl::PointCloud<pcl::PointXYZI>());

        pcl::StatisticalOutlierRemoval<pcl::PointXYZI> sor;
        sor.setInputCloud(cloud_ptr);
        sor.setMeanK(20);
        sor.setStddevMulThresh(2.0);
        sor.filter(*cloud_filtered);

        map_snapshot = *cloud_filtered;
        point_count = map_snapshot.size();

        RCLCPP_INFO(rclcpp::get_logger("map_builder"),
            "SOR cleanup: %zu -> %zu points (%.1f%% noise filtered)",
            size_before_sor, point_count,
            100.0 * (1.0 - (double)point_count / size_before_sor));
    }

    map_snapshot.width = static_cast<std::uint32_t>(map_snapshot.size());
    map_snapshot.height = 1;
    map_snapshot.is_dense = false;

    try {
        const int result = binary_compressed
            ? pcl::io::savePCDFileBinaryCompressed(file_path, map_snapshot)
            : pcl::io::savePCDFileASCII(file_path, map_snapshot);

        if (result != 0) {
            error_message = "gagal menulis file PCD ke " + file_path;
            return false;
        }
    } catch (const std::exception& ex) {
        error_message = ex.what();
        return false;
    }

    // NEW (febryan_fix): Print status DOR jelas di final stats
    RCLCPP_INFO(rclcpp::get_logger("map_builder"),
        "=== DOR FINAL STATS for this trial ===");
    RCLCPP_INFO(rclcpp::get_logger("map_builder"),
        "DOR mode               : %s", enable_dor_ ? "ENABLED" : "DISABLED");
    RCLCPP_INFO(rclcpp::get_logger("map_builder"),
        "Total points removed   : %lld", dor_total_removed_);
    RCLCPP_INFO(rclcpp::get_logger("map_builder"),
        "Total DOR cycles       : %lld", dor_cycle_count_);
    if (dor_cycle_count_ > 0) {
        RCLCPP_INFO(rclcpp::get_logger("map_builder"),
            "Average removal/cycle  : %.2f points",
            (double)dor_total_removed_ / dor_cycle_count_);
    }
    RCLCPP_INFO(rclcpp::get_logger("map_builder"),
        "Final map size         : %zu points", point_count);
    RCLCPP_INFO(rclcpp::get_logger("map_builder"),
        "=======================================");

    return true;
}

void MapBuilder::downSample(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                            pcl::PointCloud<pcl::PointXYZI>::Ptr& sampled_cloud)
{
    pcl::VoxelGrid<pcl::PointXYZI> voxel_grid_filter;
    voxel_grid_filter.setLeafSize(voxel_grid_leaf_size_, voxel_grid_leaf_size_, voxel_grid_leaf_size_);
    voxel_grid_filter.setInputCloud(input_cloud);
    voxel_grid_filter.filter(*sampled_cloud);
}

void MapBuilder::addPointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& point_cloud, Eigen::Matrix4f odom_pose,
                               Eigen::Matrix4f odom_offset, pcl::PointCloud<pcl::PointXYZ> laser_cloud1, pcl::PointCloud<pcl::PointXYZ> laser_cloud2, pcl::PointCloud<pcl::PointXYZ> laser_cloud3, pcl::PointCloud<pcl::PointXYZ> laser_cloud4, pcl::PointCloud<pcl::PointXYZ> laser_cloud5)
{
    auto t1 = std::chrono::steady_clock::now();
    sequence_num_++;

    pose_ = odom_offset*odom_pose;
    if(first_point_cloud_) {
        first_point_cloud_ = false;
        pcl::transformPointCloud(*point_cloud, *point_cloud, pose_);
        map_ += *point_cloud;
        submap_.push_back(point_cloud);
        ndt_.setInputTarget(point_cloud);
        return;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr sampled_cloud(new pcl::PointCloud<pcl::PointXYZI>());
    downSample(point_cloud, sampled_cloud);

    pcl::PointCloud<pcl::PointXYZI> output_cloud;
    ndt_.setInputSource(sampled_cloud);
    ndt_.align(output_cloud, pose_);

    pose_ = ndt_.getFinalTransformation();

    Eigen::Matrix4f pose_temp;
    pose_temp = pose_;
    tf2::Matrix3x3 data_R;
    double data_roll, data_pitch, data_yaw;
    data_R.setValue(pose_temp(0, 0), pose_temp(0, 1), pose_temp(0, 2),
               pose_temp(1, 0), pose_temp(1, 1), pose_temp(1, 2),
            pose_temp(2, 0), pose_temp(2, 1), pose_temp(2, 2));
    data_R.getRPY(data_roll, data_pitch, data_yaw);
    Eigen::AngleAxisf data_rotation (data_yaw, Eigen::Vector3f::UnitZ ());
    Eigen::Translation3f data_translation (pose_temp(0,3), pose_temp(1,3), 0);
    pose_ = (data_translation * data_rotation).matrix ();

    bool converged = ndt_.hasConverged();
    double fitness_score = ndt_.getFitnessScore();
    int final_num_iteration = ndt_.getFinalNumIteration();
    (void)final_num_iteration;

    if(!converged) {
        RCLCPP_WARN(rclcpp::get_logger("map_builder"), "NDT does not converge!!!");
    }

    float delta = sqrt(square(pose_(0, 3) - last_update_pose_(0, 3)) +
                       square(pose_(1, 3) - last_update_pose_(1, 3)));
    (void)delta;

    // NEW (febryan_fix): tambah variabel untuk profiling waktu DOR
    size_t cycle_removed = 0;
    double dor_time_ms = 0.0;

    if (true)
    {
        last_update_pose_ = pose_;

        pcl::PointCloud<pcl::PointXYZI>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        pcl::transformPointCloud(*point_cloud, *transformed_cloud, pose_);
        submap_.push_back(transformed_cloud);
        while(submap_.size() > static_cast<size_t>(submap_size_)) {
            submap_.erase(submap_.begin());
        }

        std::unique_lock<std::mutex> locker(map_mutex_);
        map_ += *transformed_cloud;

        pcl::PointCloud<pcl::PointXYZI>::Ptr map_temp (new pcl::PointCloud<pcl::PointXYZI>());
        *map_temp = map_;
        pcl::VoxelGrid<pcl::PointXYZI> vg;
        vg.setLeafSize(voxel_grid_leaf_size_, voxel_grid_leaf_size_, voxel_grid_leaf_size_);
        vg.setInputCloud(map_temp);
        vg.filter(*map_temp);
        map_ = *map_temp;

        // ============================================================
        // NEW (febryan_fix): DOR section dibungkus toggle
        // ============================================================
        // Kalau enable_dor_ == false, DOR di-skip → bisa dipakai sebagai
        // kondisi kontrol untuk membuktikan efektivitas DOR di Bab 4.
        // Kalau enable_dor_ == true, lakukan DOR ray-casting seperti biasa.
        // ============================================================
        if (enable_dor_) {
            auto t_dor_start = std::chrono::steady_clock::now();

            pcl::PointCloud<pcl::PointXYZI>::Ptr map_ptr(new pcl::PointCloud<pcl::PointXYZI>(map_));

            auto apply_dor = [&](const pcl::PointCloud<pcl::PointXYZ>& scan) -> size_t {
                size_t scan_removed = 0;
                for (const auto& pt : scan.points) {
                    float dx = pt.x - pose_(0,3);
                    float dy = pt.y - pose_(1,3);
                    float r  = std::sqrt(dx*dx + dy*dy);
                    r -= 0.1f;
                    if (r <= 0.0f) continue;

                    float theta  = std::atan2(dy, dx);
                    float midx   = pose_(0,3) + 0.5f * r * std::cos(theta);
                    float midy   = pose_(1,3) + 0.5f * r * std::sin(theta);
                    float y_half = r * 0.01745f;
                    if (y_half < 0.03f) y_half = 0.03f;

                    pcl::CropBox<pcl::PointXYZI> cb;
                    cb.setInputCloud(map_ptr);
                    cb.setMin(Eigen::Vector4f(-0.5f*r, -y_half, 0.0f, 0.0f));
                    cb.setMax(Eigen::Vector4f( 0.5f*r,  y_half, 1.2f, 0.0f));
                    cb.setTranslation(Eigen::Vector3f(midx, midy, 0.0f));
                    cb.setRotation(Eigen::Vector3f(0.0f, 0.0f, theta));
                    cb.setNegative(true);

                    size_t size_before = map_ptr->size();
                    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>());
                    cb.filter(*filtered);
                    size_t size_after = filtered->size();

                    scan_removed += (size_before - size_after);
                    map_ptr = filtered;
                }
                return scan_removed;
            };

            cycle_removed += apply_dor(laser_cloud1);
            cycle_removed += apply_dor(laser_cloud2);
            cycle_removed += apply_dor(laser_cloud3);
            cycle_removed += apply_dor(laser_cloud4);
            cycle_removed += apply_dor(laser_cloud5);
            map_ = *map_ptr;

            auto t_dor_end = std::chrono::steady_clock::now();
            dor_time_ms = std::chrono::duration_cast<std::chrono::duration<double>>(
                              t_dor_end - t_dor_start).count() * 1000.0;
        }
        // ============================================================

        // Counter cycle DOR tetap di-increment baik DOR ON maupun OFF,
        // supaya kita tahu berapa cycle berjalan total per trial.
        dor_total_removed_ += cycle_removed;
        dor_cycle_count_++;

        pcl::PointCloud<pcl::PointXYZI>::Ptr target_cloud(new pcl::PointCloud<pcl::PointXYZI>());
        for(size_t i = 0; i < submap_.size(); ++i) {
            *target_cloud += *submap_[i];
        }

        ndt_.setInputTarget(target_cloud);
    }

    auto t2 = std::chrono::steady_clock::now();
    auto delta_t = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1);

    std::cout << "-------------------------------------" << std::endl;
    std::cout << "Sequence number: " << sequence_num_ << std::endl;
    std::cout << "DOR mode       : " << (enable_dor_ ? "ON" : "OFF") << std::endl;
    std::cout << "Map size       : " << map_.size() << " points" << std::endl;
    std::cout << "Fitness score  : " << fitness_score << std::endl;
    std::cout << "Cost time total: " << delta_t.count() * 1000.0 << " ms" << std::endl;
    if (enable_dor_) {
        std::cout << "  DOR time     : " << dor_time_ms << " ms" << std::endl;
        std::cout << "  DOR this cyc : " << cycle_removed << " pts removed" << std::endl;
        std::cout << "  DOR total    : " << dor_total_removed_ << " pts (over "
                  << dor_cycle_count_ << " cycles)" << std::endl;
    } else {
        std::cout << "  DOR skipped  : (mode OFF)" << std::endl;
    }
    std::cout << "-------------------------------------" << std::endl;
}

void MapBuilder::getPoseGraph(std::vector<Eigen::Vector3d>& nodes,
                              std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>>& edges)
{
    for(g2o::SparseOptimizer::VertexIDMap::iterator it = optimizer_.vertices().begin(); it != optimizer_.vertices().end(); ++it) {
        g2o::VertexSE3* v = dynamic_cast<g2o::VertexSE3*>(it->second);
        Eigen::Vector3d pt = v->estimate().translation();
        nodes.push_back(pt);
    }

   for(g2o::SparseOptimizer::EdgeSet::iterator it = optimizer_.edges().begin(); it != optimizer_.edges().end(); ++it) {
       g2o::EdgeSE3* e = dynamic_cast<g2o::EdgeSE3*>(*it);
       g2o::VertexSE3* v1 = dynamic_cast<g2o::VertexSE3*>(e->vertices()[0]);
       g2o::VertexSE3* v2 = dynamic_cast<g2o::VertexSE3*>(e->vertices()[1]);
       Eigen::Vector3d pt1 = v1->estimate().translation();
       Eigen::Vector3d pt2 = v2->estimate().translation();
       edges.push_back(std::make_pair(pt1, pt2));
   }
}

} // namespace lidar_slam_3d
