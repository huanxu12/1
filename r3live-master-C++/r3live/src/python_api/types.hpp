#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <vector>

// Lightweight POD structures mirroring Python-side data contracts.
// NOTE: Full conversion helpers are implemented in types.cpp.

struct ImuSample
{
    double t = 0.0;
    double ax = 0.0;
    double ay = 0.0;
    double az = 0.0;
    double gx = 0.0;
    double gy = 0.0;
    double gz = 0.0;
};

struct LidarPoint
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double intensity = 0.0;
    double curvature = 0.0; // Relative time within the scan
};

struct State29
{
    Eigen::Matrix3d rot_end = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pos_end = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel_end = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_g = Eigen::Vector3d::Zero();
    Eigen::Vector3d bias_a = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity = Eigen::Vector3d::Zero();
    Eigen::Matrix3d rot_ext_i2c = Eigen::Matrix3d::Identity();
    Eigen::Vector3d pos_ext_i2c = Eigen::Vector3d::Zero();
    double td_ext_i2c_delta = 0.0;
    Eigen::Matrix<double, 4, 1> cam_intrinsic = Eigen::Matrix<double, 4, 1>::Zero();
    Eigen::Matrix<double, 29, 29> cov = Eigen::Matrix<double, 29, 29>::Zero();
    double last_update_time = 0.0;
    double td_ext_i2c = 0.0;
};

struct LioParams
{
    int lio_update_point_step = 4;
    int max_iteration = 2;
    double lidar_time_delay = 0.0;
    double filter_size_map = 0.3;
    double fov_degree = 360.0;
    double voxel_downsample_size_surf = 0.3;
    double voxel_downsample_size_axis_z = 0.3;
    double cube_side_length = 100.0;
    double maximum_pt_kdtree_dis = 0.5;
    double maximum_residual = 0.3;
    double planar_check_threshold = 0.1;
    double long_range_point_dis = 500.0;
    bool publish_feature_map = false;
    bool enable_fov_check = true;
    bool enable_downsample = true;
};

struct VioParams
{
    int image_width = 1280;
    int image_height = 1024;
    Eigen::Matrix3d K = Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 5, 1> dist = Eigen::Matrix<double, 5, 1>::Zero();
    Eigen::Matrix3d ext_R = Eigen::Matrix3d::Identity();
    Eigen::Vector3d ext_t = Eigen::Vector3d::Zero();
    int estimate_i2c_extrinsic = 1;
    int estimate_intrinsic = 1;
    int maximum_vio_tracked_pts = 600;
    double image_downsample_ratio = 1.0;
    double cam_measurement_weight = 1e-3;
    int esikf_iter_times = 2;
    double huber_outlier_threshold = 1.0;
};

// Forward declarations for conversion helpers implemented in types.cpp
class StatesGroup;

State29 StatesGroupToState29(const StatesGroup &state);
void State29ToStatesGroup(const State29 &src, StatesGroup &dst);

std::vector<Eigen::Vector3d> LidarPointsToEigen(const std::vector<LidarPoint> &pts);
