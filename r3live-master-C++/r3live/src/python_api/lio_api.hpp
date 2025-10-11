#pragma once

#include <array>
#include <deque>
#include <memory>
#include <mutex>
#include <vector>
#include <limits>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "loam/include/common_lib.h"
#include "loam/IMU_Processing.hpp"
#include "loam/include/kd_tree/ikd_Tree.h"
#include "python_api/types.hpp"

using PointType = pcl::PointXYZINormal;

static constexpr int kLaserCloudWidth = 48;
static constexpr int kLaserCloudHeight = 48;
static constexpr int kLaserCloudDepth = 48;
static constexpr int kLaserCloudNum = kLaserCloudWidth * kLaserCloudHeight * kLaserCloudDepth;

class LioHandle
{
public:
    LioHandle(const LioParams &params, const State29 &init_state);
    ~LioHandle();

    LioHandle(const LioHandle &) = delete;
    LioHandle &operator=(const LioHandle &) = delete;

    LioHandle(LioHandle &&) = delete;
    LioHandle &operator=(LioHandle &&) = delete;

    const LioParams &params() const { return params_; }
    const StatesGroup &state() const { return state_; }
    StatesGroup &mutable_state() { return state_; }

    State29 ProcessFrame(const std::vector<LidarPoint> &frame_pts,
                         const std::vector<ImuSample> &imu_since_last,
                         double frame_begin_time,
                         double frame_end_time);

    std::vector<LidarPoint> DumpCurrentMap() const;

    State29 CurrentState() const;

    std::vector<State29> ConsumeIterationStates();

private:
    void BuildInitialMap(const pcl::PointCloud<PointType>::ConstPtr &frame_pts);
    void UpdateStateFromMeasurements(double frame_begin_time,
                                     double frame_end_time);

    int GetCubeIndex(int i, int j, int k) const;
    bool CenterInFOV(const Eigen::Vector3f &cube_center) const;
    bool CornerInFOV(const Eigen::Vector3f &corner) const;
    Eigen::Vector3f TransformPointBodyToWorld(const Eigen::Vector3f &body) const;
    void UpdateFovBoxes();
    struct MeasurementSummary { int count; double mean_residual; };
    MeasurementSummary BuildLioMeasurements();
    bool FitPlane(const PointVector &neighbors, Eigen::Vector3f &normal, float &pd) const;

    LioParams params_{};
    StatesGroup state_;
    std::unique_ptr<ImuProcess> imu_processor_;
    std::shared_ptr<KD_TREE> ikd_tree_;
    pcl::PointCloud<PointType>::Ptr laser_cloud_map_;
    pcl::VoxelGrid<PointType> downsample_filter_;
    pcl::PointCloud<PointType>::Ptr feats_undistort_;
    pcl::PointCloud<PointType>::Ptr feats_downsampled_;
    pcl::PointCloud<PointType>::Ptr feats_down_updated_;
    pcl::PointCloud<PointType>::Ptr laser_cloud_ori_;
    pcl::PointCloud<PointType>::Ptr coeff_sel_;
    std::vector<PointVector> nearest_points_;
    std::vector<double> residuals_;
    std::vector<bool> point_selected_;
    bool map_initialized_ = false;
    double filter_size_map_min_ = 0.3;
    double fov_deg_ = 360.0;
    double half_fov_cos_ = 0.0;
    double cube_len_ = 0.0;
    int fov_range_ = 4;
    int laser_cloud_cen_width_ = kLaserCloudWidth / 2;
    int laser_cloud_cen_height_ = kLaserCloudHeight / 2;
    int laser_cloud_cen_depth_ = kLaserCloudDepth / 2;

    pcl::PointCloud<PointType>::Ptr feats_from_map_;
    pcl::PointCloud<PointType>::Ptr cube_points_add_;
    std::array<pcl::PointCloud<PointType>::Ptr, kLaserCloudNum> feats_array_;
    std::array<bool, kLaserCloudNum> last_in_fov_{};
    std::array<bool, kLaserCloudNum> now_in_fov_{};
    std::array<bool, kLaserCloudNum> cube_updated_{};
    std::array<int, kLaserCloudNum> laser_cloud_valid_ind_{};
    int laser_cloud_valid_num_ = 0;
    int max_iterations_ = 2;
    std::vector<BoxPointType> cubes_need_remove_;
    std::vector<BoxPointType> cubes_need_add_;

    Eigen::Vector3f x_axis_point_body_ = Eigen::Vector3f::Zero();
    Eigen::Vector3f x_axis_point_world_ = Eigen::Vector3f::Zero();

    mutable std::mutex mutex_;
    std::vector<State29> iteration_states_;
};

std::unique_ptr<LioHandle> initialize_lio(const LioParams &params, const State29 &init_state);

State29 process_lio_frame(LioHandle &handle,
                          const std::vector<LidarPoint> &frame_pts,
                          const std::vector<ImuSample> &imu_since_last,
                          double frame_begin_time,
                          double frame_end_time);

std::vector<LidarPoint> get_current_map(LioHandle &handle);
