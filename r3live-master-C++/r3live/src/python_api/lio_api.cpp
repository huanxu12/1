#include "python_api/lio_api.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#include <pcl/filters/voxel_grid.h>

#include <Eigen/Eigenvalues>

#include "loam/IMU_Processing.hpp"

namespace
{
constexpr int kNumMatchPoints = 5;
constexpr double kLaserPointCov = 0.00015;
}

#include "python_api/types.hpp"
#include <sensor_msgs/Imu.h>

LioHandle::LioHandle(const LioParams &params, const State29 &init_state)
    : params_(params)
    , state_()
    , imu_processor_(new ImuProcess())
    , ikd_tree_(std::make_shared<KD_TREE>())
    , laser_cloud_map_(new pcl::PointCloud<PointType>())
    , feats_undistort_(new pcl::PointCloud<PointType>())
    , feats_downsampled_(new pcl::PointCloud<PointType>())
{
    State29ToStatesGroup(init_state, state_);
    imu_processor_->imu_need_init_ = true;

    filter_size_map_min_ = params.filter_size_map;
    downsample_filter_.setLeafSize(params.voxel_downsample_size_surf,
                                  params.voxel_downsample_size_surf,
                                  params.voxel_downsample_size_axis_z);

    fov_deg_ = params.fov_degree;
    half_fov_cos_ = std::cos((fov_deg_ + 10.0) * 0.5 * M_PI / 180.0);
    cube_len_ = params.cube_side_length;
    fov_range_ = 4; // keep default from original implementation
    laser_cloud_cen_width_ = kLaserCloudWidth / 2;
    laser_cloud_cen_height_ = kLaserCloudHeight / 2;
    laser_cloud_cen_depth_ = kLaserCloudDepth / 2;

    feats_down_updated_ = pcl::PointCloud<PointType>::Ptr(new pcl::PointCloud<PointType>());
    laser_cloud_ori_ = pcl::PointCloud<PointType>::Ptr(new pcl::PointCloud<PointType>());
    coeff_sel_ = pcl::PointCloud<PointType>::Ptr(new pcl::PointCloud<PointType>());
    feats_from_map_ = pcl::PointCloud<PointType>::Ptr(new pcl::PointCloud<PointType>());
    cube_points_add_ = pcl::PointCloud<PointType>::Ptr(new pcl::PointCloud<PointType>());

    ikd_tree_->set_downsample_param(static_cast<float>(params.filter_size_map));

    for (std::size_t i = 0; i < feats_array_.size(); ++i)
    {
        feats_array_[i].reset(new pcl::PointCloud<PointType>());
        last_in_fov_[i] = false;
        now_in_fov_[i] = false;
        cube_updated_[i] = false;
        laser_cloud_valid_ind_[i] = 0;
    }

    x_axis_point_body_ = Eigen::Vector3f(LIDAR_SP_LEN, 0.0f, 0.0f);
    x_axis_point_world_ = TransformPointBodyToWorld(x_axis_point_body_);
    max_iterations_ = std::max(1, params.max_iteration);
}

LioHandle::~LioHandle() = default;

State29 LioHandle::ProcessFrame(const std::vector<LidarPoint> &frame_pts,
                                const std::vector<ImuSample> &imu_since_last,
                                double frame_begin_time,
                                double frame_end_time)
{
    std::lock_guard<std::mutex> lock(mutex_);

    MeasureGroup meas;
    meas.lidar_beg_time = frame_begin_time;
    meas.lidar_end_time = frame_end_time;
    meas.lidar->clear();
    for (const auto &p : frame_pts)
    {
        PointType pt;
        pt.x = static_cast<float>(p.x);
        pt.y = static_cast<float>(p.y);
        pt.z = static_cast<float>(p.z);
        pt.intensity = static_cast<float>(p.intensity);
        pt.curvature = static_cast<float>(p.curvature);
        meas.lidar->push_back(pt);
    }

    meas.imu.clear();
    meas.imu.resize(imu_since_last.size());
    for (std::size_t i = 0; i < imu_since_last.size(); ++i)
    {
        const auto &imu = imu_since_last[i];
        sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu());
        msg->header.stamp = ros::Time(imu.t);
        msg->linear_acceleration.x = imu.ax;
        msg->linear_acceleration.y = imu.ay;
        msg->linear_acceleration.z = imu.az;
        msg->angular_velocity.x = imu.gx;
        msg->angular_velocity.y = imu.gy;
        msg->angular_velocity.z = imu.gz;
        meas.imu[i] = msg;
    }

    feats_undistort_->clear();
    imu_processor_->Process(meas, state_, feats_undistort_);

    UpdateStateFromMeasurements(frame_begin_time, frame_end_time);

    state_.last_update_time = frame_end_time;
    return StatesGroupToState29(state_);
}

std::vector<LidarPoint> LioHandle::DumpCurrentMap() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<LidarPoint> out;
    out.reserve(laser_cloud_map_->size());
    for (const auto &pt : *laser_cloud_map_)
    {
        LidarPoint q;
        q.x = pt.x;
        q.y = pt.y;
        q.z = pt.z;
        q.intensity = pt.intensity;
        q.curvature = pt.curvature;
        out.push_back(q);
    }
    return out;
}

void LioHandle::BuildInitialMap(const pcl::PointCloud<PointType>::ConstPtr &frame_pts)
{
    if (frame_pts && !frame_pts->empty())
    {
        *laser_cloud_map_ = *frame_pts;
        ikd_tree_->Build(laser_cloud_map_->points);
        map_initialized_ = true;
    }
}

void LioHandle::UpdateStateFromMeasurements(double frame_begin_time,
                                            double frame_end_time)
{
    (void)frame_begin_time;
    (void)frame_end_time;

    if (feats_undistort_->empty())
    {
        return;
    }

    iteration_states_.clear();
    iteration_states_.reserve(std::max(1, max_iterations_));

    downsample_filter_.setInputCloud(feats_undistort_);
    downsample_filter_.filter(*feats_downsampled_);

    if (!map_initialized_)
    {
        BuildInitialMap(feats_downsampled_);
        return;
    }

    if (ikd_tree_->Root_Node == nullptr)
    {
        BuildInitialMap(feats_downsampled_);
        return;
    }

    if (!feats_downsampled_->empty())
    {
        ikd_tree_->Add_Points(feats_downsampled_->points, params_.enable_downsample);
        laser_cloud_map_->insert(laser_cloud_map_->end(), feats_downsampled_->begin(), feats_downsampled_->end());
    }

    UpdateFovBoxes();

    if (!cubes_need_remove_.empty())
    {
        ikd_tree_->Delete_Point_Boxes(cubes_need_remove_);
    }

    if (!cubes_need_add_.empty())
    {
        ikd_tree_->Add_Point_Boxes(cubes_need_add_);
    }

    if (!cube_points_add_->empty())
    {
        ikd_tree_->Add_Points(cube_points_add_->points, true);
    }

    constexpr double kRotConvergeDeg = 0.05;
    constexpr double kTransConvergeCm = 1.5;
    constexpr double kResidualImprovementRatio = 0.01;
    constexpr int kMaxRematchAttempts = 2;
    double last_rot_deg = std::numeric_limits<double>::infinity();
    double last_trans_cm = std::numeric_limits<double>::infinity();
    double last_mean_residual = std::numeric_limits<double>::infinity();
    int rematch_attempt = 0;

    for (int iter = 0; iter < max_iterations_; ++iter)
    {
        MeasurementSummary summary = BuildLioMeasurements();

        const int meas_count = summary.count;
        if (meas_count < 5)
        {
            break;
        }

        if (iter > 0 && last_mean_residual < std::numeric_limits<double>::infinity())
        {
            double improvement = last_mean_residual - summary.mean_residual;
            double required = kResidualImprovementRatio * std::max(1.0, last_mean_residual);
            if (improvement < required)
            {
                if (rematch_attempt < kMaxRematchAttempts)
                {
                    ++rematch_attempt;
                    last_mean_residual = summary.mean_residual;
                    last_rot_deg = std::numeric_limits<double>::infinity();
                    last_trans_cm = std::numeric_limits<double>::infinity();
                    continue;
                }
            }
            else
            {
                rematch_attempt = 0;
            }
        }

        constexpr int kStateDim = DIM_OF_STATES;
        Eigen::MatrixXd H(meas_count, kStateDim);
        H.setZero();
        Eigen::VectorXd meas_vec(meas_count);

        for (int i = 0; i < meas_count; ++i)
        {
            const PointType &laser_p = laser_cloud_ori_->points[i];
            Eigen::Vector3d point_this(laser_p.x, laser_p.y, laser_p.z);
            point_this += Lidar_offset_to_IMU;

            Eigen::Matrix3d point_cross;
            point_cross << 0.0, -point_this(2), point_this(1),
                point_this(2), 0.0, -point_this(0),
                -point_this(1), point_this(0), 0.0;

            const PointType &norm_p = coeff_sel_->points[i];
            Eigen::Vector3d norm_vec(norm_p.x, norm_p.y, norm_p.z);

            Eigen::Vector3d A = point_cross * state_.rot_end.transpose() * norm_vec;
            H.block<1, 3>(i, 0) = A.transpose();
            H.block<1, 3>(i, 3) = norm_vec.transpose();

            meas_vec(i) = -norm_p.intensity;
        }

        Eigen::MatrixXd R = kLaserPointCov * Eigen::MatrixXd::Identity(meas_count, meas_count);
        Eigen::MatrixXd I_state = Eigen::MatrixXd::Identity(kStateDim, kStateDim);
        Eigen::MatrixXd S = H * state_.cov * H.transpose() + R;

        Eigen::MatrixXd K = state_.cov * H.transpose() * S.ldlt().solve(Eigen::MatrixXd::Identity(meas_count, meas_count));
        Eigen::Matrix<double, kStateDim, 1> delta = K * meas_vec;

        state_.rot_end = state_.rot_end * Exp(delta(0), delta(1), delta(2));
        state_.pos_end += delta.segment<3>(3);
        state_.vel_end += delta.segment<3>(6);
        state_.bias_g += delta.segment<3>(9);
        state_.bias_a += delta.segment<3>(12);
#if ESTIMATE_GRAVITY
        state_.gravity += delta.segment<3>(15);
        int offset = 18;
#else
        int offset = 15;
#endif
#if ENABLE_CAMERA_OBS
        state_.rot_ext_i2c = state_.rot_ext_i2c * Exp(delta(offset + 0), delta(offset + 1), delta(offset + 2));
        state_.pos_ext_i2c += delta.segment<3>(offset + 3);
        state_.td_ext_i2c_delta += delta(offset + 6);
        state_.cam_intrinsic += delta.segment<4>(offset + 7);
        offset += 11;
#else
        (void)offset;
#endif

        state_.cov = (I_state - K * H) * state_.cov;
        state_.cov = 0.5 * (state_.cov + state_.cov.transpose());

        state_.last_update_time = frame_end_time;
        iteration_states_.push_back(StatesGroupToState29(state_));

        double rot_deg = delta.head<3>().norm() * 57.295779513;
        double trans_cm = delta.segment<3>(3).norm() * 100.0;

        if (rot_deg < kRotConvergeDeg && trans_cm < kTransConvergeCm)
        {
            break;
        }

        if (std::abs(rot_deg - last_rot_deg) < 1e-3 &&
            std::abs(trans_cm - last_trans_cm) < 1e-3 &&
            std::abs(summary.mean_residual - last_mean_residual) < 1e-4)
        {
            break;
        }

        last_rot_deg = rot_deg;
        last_trans_cm = trans_cm;
        last_mean_residual = summary.mean_residual;
    }

    state_.last_update_time = frame_end_time;
}

State29 LioHandle::CurrentState() const
{
    return StatesGroupToState29(state_);
}

std::vector<State29> LioHandle::ConsumeIterationStates()
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<State29> out;
    out.swap(iteration_states_);
    return out;
}

State29 process_lio_frame(LioHandle &handle,
                          const std::vector<LidarPoint> &frame_pts,
                          const std::vector<ImuSample> &imu_since_last,
                          double frame_begin_time,
                          double frame_end_time)
{
    return handle.ProcessFrame(frame_pts, imu_since_last, frame_begin_time, frame_end_time);
}

std::unique_ptr<LioHandle> initialize_lio(const LioParams &params, const State29 &init_state)
{
    return std::make_unique<LioHandle>(params, init_state);
}

std::vector<LidarPoint> get_current_map(LioHandle &handle)
{
    return handle.DumpCurrentMap();
}

int LioHandle::GetCubeIndex(int i, int j, int k) const
{
    return i + kLaserCloudWidth * j + kLaserCloudWidth * kLaserCloudHeight * k;
}

Eigen::Vector3f LioHandle::TransformPointBodyToWorld(const Eigen::Vector3f &body) const
{
    Eigen::Vector3d body_d = body.cast<double>();
    Eigen::Vector3d global = state_.rot_end * (body_d + Lidar_offset_to_IMU) + state_.pos_end;
    return global.cast<float>();
}

bool LioHandle::CenterInFOV(const Eigen::Vector3f &cube_center) const
{
    if (cube_len_ <= 0.0)
    {
        return true;
    }

    Eigen::Vector3f diff = state_.pos_end.cast<float>() - cube_center;
    float squared_side1 = diff.dot(diff);
    if (squared_side1 < 0.4f * static_cast<float>(cube_len_ * cube_len_))
    {
        return true;
    }

    Eigen::Vector3f diff2 = x_axis_point_world_ - cube_center;
    float squared_side2 = diff2.dot(diff2);
    float denom = 2.0f * static_cast<float>(LIDAR_SP_LEN) * std::sqrt(std::max(squared_side1, 1e-6f));
    if (denom <= 1e-6f)
    {
        return true;
    }

    float ang_cos = (static_cast<float>(LIDAR_SP_LEN * LIDAR_SP_LEN) + squared_side1 - squared_side2) / denom;
    ang_cos = std::max(-1.0f, std::min(1.0f, ang_cos));
    return ang_cos > static_cast<float>(half_fov_cos_);
}

bool LioHandle::CornerInFOV(const Eigen::Vector3f &corner) const
{
    Eigen::Vector3f diff = state_.pos_end.cast<float>() - corner;
    float squared_side1 = diff.dot(diff);
    Eigen::Vector3f diff2 = x_axis_point_world_ - corner;
    float squared_side2 = diff2.dot(diff2);
    float denom = 2.0f * static_cast<float>(LIDAR_SP_LEN) * std::sqrt(std::max(squared_side1, 1e-6f));
    if (denom <= 1e-6f)
    {
        return true;
    }

    float ang_cos = (static_cast<float>(LIDAR_SP_LEN * LIDAR_SP_LEN) + squared_side1 - squared_side2) / denom;
    ang_cos = std::max(-1.0f, std::min(1.0f, ang_cos));
    return ang_cos > static_cast<float>(half_fov_cos_);
}

void LioHandle::UpdateFovBoxes()
{
    if (cube_len_ <= 0.0)
    {
        return;
    }

    x_axis_point_world_ = TransformPointBodyToWorld(x_axis_point_body_);

    int centerCubeI = static_cast<int>((state_.pos_end(0) + 0.5 * cube_len_) / cube_len_) + laser_cloud_cen_width_;
    int centerCubeJ = static_cast<int>((state_.pos_end(1) + 0.5 * cube_len_) / cube_len_) + laser_cloud_cen_height_;
    int centerCubeK = static_cast<int>((state_.pos_end(2) + 0.5 * cube_len_) / cube_len_) + laser_cloud_cen_depth_;

    if (state_.pos_end(0) + 0.5 * cube_len_ < 0)
        --centerCubeI;
    if (state_.pos_end(1) + 0.5 * cube_len_ < 0)
        --centerCubeJ;
    if (state_.pos_end(2) + 0.5 * cube_len_ < 0)
        --centerCubeK;

    auto shift_x_positive = [&]() {
        for (int j = 0; j < kLaserCloudHeight; ++j)
        {
            for (int k = 0; k < kLaserCloudDepth; ++k)
            {
                int i = kLaserCloudWidth - 1;
                int idx = GetCubeIndex(i, j, k);
                auto cube_ptr = feats_array_[idx];
                bool last_flag = last_in_fov_[idx];
                for (; i >= 1; --i)
                {
                    feats_array_[GetCubeIndex(i, j, k)] = feats_array_[GetCubeIndex(i - 1, j, k)];
                    last_in_fov_[GetCubeIndex(i, j, k)] = last_in_fov_[GetCubeIndex(i - 1, j, k)];
                }
                feats_array_[GetCubeIndex(0, j, k)] = cube_ptr;
                last_in_fov_[GetCubeIndex(0, j, k)] = last_flag;
                cube_ptr->clear();
            }
        }
    };

    auto shift_x_negative = [&]() {
        for (int j = 0; j < kLaserCloudHeight; ++j)
        {
            for (int k = 0; k < kLaserCloudDepth; ++k)
            {
                int i = 0;
                int idx = GetCubeIndex(i, j, k);
                auto cube_ptr = feats_array_[idx];
                bool last_flag = last_in_fov_[idx];
                for (; i < kLaserCloudWidth - 1; ++i)
                {
                    feats_array_[GetCubeIndex(i, j, k)] = feats_array_[GetCubeIndex(i + 1, j, k)];
                    last_in_fov_[GetCubeIndex(i, j, k)] = last_in_fov_[GetCubeIndex(i + 1, j, k)];
                }
                feats_array_[GetCubeIndex(kLaserCloudWidth - 1, j, k)] = cube_ptr;
                last_in_fov_[GetCubeIndex(kLaserCloudWidth - 1, j, k)] = last_flag;
                cube_ptr->clear();
            }
        }
    };

    auto shift_y_positive = [&]() {
        for (int i = 0; i < kLaserCloudWidth; ++i)
        {
            for (int k = 0; k < kLaserCloudDepth; ++k)
            {
                int j = kLaserCloudHeight - 1;
                int idx = GetCubeIndex(i, j, k);
                auto cube_ptr = feats_array_[idx];
                bool last_flag = last_in_fov_[idx];
                for (; j >= 1; --j)
                {
                    feats_array_[GetCubeIndex(i, j, k)] = feats_array_[GetCubeIndex(i, j - 1, k)];
                    last_in_fov_[GetCubeIndex(i, j, k)] = last_in_fov_[GetCubeIndex(i, j - 1, k)];
                }
                feats_array_[GetCubeIndex(i, 0, k)] = cube_ptr;
                last_in_fov_[GetCubeIndex(i, 0, k)] = last_flag;
                cube_ptr->clear();
            }
        }
    };

    auto shift_y_negative = [&]() {
        for (int i = 0; i < kLaserCloudWidth; ++i)
        {
            for (int k = 0; k < kLaserCloudDepth; ++k)
            {
                int j = 0;
                int idx = GetCubeIndex(i, j, k);
                auto cube_ptr = feats_array_[idx];
                bool last_flag = last_in_fov_[idx];
                for (; j < kLaserCloudHeight - 1; ++j)
                {
                    feats_array_[GetCubeIndex(i, j, k)] = feats_array_[GetCubeIndex(i, j + 1, k)];
                    last_in_fov_[GetCubeIndex(i, j, k)] = last_in_fov_[GetCubeIndex(i, j + 1, k)];
                }
                feats_array_[GetCubeIndex(i, kLaserCloudHeight - 1, k)] = cube_ptr;
                last_in_fov_[GetCubeIndex(i, kLaserCloudHeight - 1, k)] = last_flag;
                cube_ptr->clear();
            }
        }
    };

    auto shift_z_positive = [&]() {
        for (int i = 0; i < kLaserCloudWidth; ++i)
        {
            for (int j = 0; j < kLaserCloudHeight; ++j)
            {
                int k = kLaserCloudDepth - 1;
                int idx = GetCubeIndex(i, j, k);
                auto cube_ptr = feats_array_[idx];
                bool last_flag = last_in_fov_[idx];
                for (; k >= 1; --k)
                {
                    feats_array_[GetCubeIndex(i, j, k)] = feats_array_[GetCubeIndex(i, j, k - 1)];
                    last_in_fov_[GetCubeIndex(i, j, k)] = last_in_fov_[GetCubeIndex(i, j, k - 1)];
                }
                feats_array_[GetCubeIndex(i, j, 0)] = cube_ptr;
                last_in_fov_[GetCubeIndex(i, j, 0)] = last_flag;
                cube_ptr->clear();
            }
        }
    };

    auto shift_z_negative = [&]() {
        for (int i = 0; i < kLaserCloudWidth; ++i)
        {
            for (int j = 0; j < kLaserCloudHeight; ++j)
            {
                int k = 0;
                int idx = GetCubeIndex(i, j, k);
                auto cube_ptr = feats_array_[idx];
                bool last_flag = last_in_fov_[idx];
                for (; k < kLaserCloudDepth - 1; ++k)
                {
                    feats_array_[GetCubeIndex(i, j, k)] = feats_array_[GetCubeIndex(i, j, k + 1)];
                    last_in_fov_[GetCubeIndex(i, j, k)] = last_in_fov_[GetCubeIndex(i, j, k + 1)];
                }
                feats_array_[GetCubeIndex(i, j, kLaserCloudDepth - 1)] = cube_ptr;
                last_in_fov_[GetCubeIndex(i, j, kLaserCloudDepth - 1)] = last_flag;
                cube_ptr->clear();
            }
        }
    };

    while (centerCubeI < fov_range_ + 1)
    {
        shift_x_positive();
        ++centerCubeI;
        ++laser_cloud_cen_width_;
    }
    while (centerCubeI >= kLaserCloudWidth - (fov_range_ + 1))
    {
        shift_x_negative();
        --centerCubeI;
        --laser_cloud_cen_width_;
    }

    while (centerCubeJ < fov_range_ + 1)
    {
        shift_y_positive();
        ++centerCubeJ;
        ++laser_cloud_cen_height_;
    }
    while (centerCubeJ >= kLaserCloudHeight - (fov_range_ + 1))
    {
        shift_y_negative();
        --centerCubeJ;
        --laser_cloud_cen_height_;
    }

    while (centerCubeK < fov_range_ + 1)
    {
        shift_z_positive();
        ++centerCubeK;
        ++laser_cloud_cen_depth_;
    }
    while (centerCubeK >= kLaserCloudDepth - (fov_range_ + 1))
    {
        shift_z_negative();
        --centerCubeK;
        --laser_cloud_cen_depth_;
    }

    cube_points_add_->clear();
    feats_from_map_->clear();
    std::fill(now_in_fov_.begin(), now_in_fov_.end(), false);
    cubes_need_remove_.clear();
    cubes_need_add_.clear();

    laser_cloud_valid_num_ = 0;

    const bool enable_fov = params_.enable_fov_check;
    const float half_len = static_cast<float>(0.5 * cube_len_);
    const Eigen::Vector3f half_vec(half_len, half_len, half_len);

    auto make_box = [&](int i, int j, int k) {
        BoxPointType box{};
        const float min_x = static_cast<float>((i - laser_cloud_cen_width_) * cube_len_) - half_len;
        const float min_y = static_cast<float>((j - laser_cloud_cen_height_) * cube_len_) - half_len;
        const float min_z = static_cast<float>((k - laser_cloud_cen_depth_) * cube_len_) - half_len;
        box.vertex_min[0] = min_x;
        box.vertex_min[1] = min_y;
        box.vertex_min[2] = min_z;
        box.vertex_max[0] = min_x + static_cast<float>(cube_len_);
        box.vertex_max[1] = min_y + static_cast<float>(cube_len_);
        box.vertex_max[2] = min_z + static_cast<float>(cube_len_);
        return box;
    };

    for (int i = 0; i < kLaserCloudWidth; ++i)
    {
        for (int j = 0; j < kLaserCloudHeight; ++j)
        {
            for (int k = 0; k < kLaserCloudDepth; ++k)
            {
                const int idx = GetCubeIndex(i, j, k);
                const float cx = static_cast<float>((i - laser_cloud_cen_width_) * cube_len_);
                const float cy = static_cast<float>((j - laser_cloud_cen_height_) * cube_len_);
                const float cz = static_cast<float>((k - laser_cloud_cen_depth_) * cube_len_);
                Eigen::Vector3f center(cx, cy, cz);

                bool in_fov = true;
                if (enable_fov)
                {
                    in_fov = CenterInFOV(center);
                    if (!in_fov)
                    {
                        for (int dx = -1; dx <= 1 && !in_fov; dx += 2)
                        {
                            for (int dy = -1; dy <= 1 && !in_fov; dy += 2)
                            {
                                for (int dz = -1; dz <= 1 && !in_fov; dz += 2)
                                {
                                    Eigen::Vector3f corner = center + Eigen::Vector3f(dx * half_len, dy * half_len, dz * half_len);
                                    if (CornerInFOV(corner))
                                    {
                                        in_fov = true;
                                    }
                                }
                            }
                        }
                    }
                }

                if (in_fov)
                {
                    now_in_fov_[idx] = true;
                    if (laser_cloud_valid_num_ < static_cast<int>(laser_cloud_valid_ind_.size()))
                    {
                        laser_cloud_valid_ind_[laser_cloud_valid_num_++] = idx;
                    }

                    if (!feats_array_[idx]->empty())
                    {
                        feats_from_map_->points.insert(feats_from_map_->points.end(),
                                                       feats_array_[idx]->points.begin(),
                                                       feats_array_[idx]->points.end());
                    }

                    if (!last_in_fov_[idx])
                    {
                        cubes_need_add_.push_back(make_box(i, j, k));
                        if (!feats_array_[idx]->empty())
                        {
                            cube_points_add_->points.insert(cube_points_add_->points.end(),
                                                            feats_array_[idx]->points.begin(),
                                                            feats_array_[idx]->points.end());
                        }
                    }
                }
                else
                {
                    now_in_fov_[idx] = false;
                    if (last_in_fov_[idx])
                    {
                        cubes_need_remove_.push_back(make_box(i, j, k));
                    }
                }
            }
        }
    }

    feats_from_map_->width = feats_from_map_->points.size();
    feats_from_map_->height = 1;
    feats_from_map_->is_dense = false;

    cube_points_add_->width = cube_points_add_->points.size();
    cube_points_add_->height = 1;
    cube_points_add_->is_dense = false;

    for (std::size_t n = 0; n < last_in_fov_.size(); ++n)
    {
        last_in_fov_[n] = now_in_fov_[n];
    }
}

LioHandle::MeasurementSummary LioHandle::BuildLioMeasurements()
{
    laser_cloud_ori_->points.clear();
    coeff_sel_->points.clear();

    const int step = std::max(1, params_.lio_update_point_step);
    const std::size_t N = feats_downsampled_->points.size();

    if (nearest_points_.size() < N)
    {
        nearest_points_.resize(N);
    }
    if (residuals_.size() < N)
    {
        residuals_.assign(N, 1000.0);
    }
    else
    {
        std::fill(residuals_.begin(), residuals_.end(), 1000.0);
    }
    if (point_selected_.size() < N)
    {
        point_selected_.assign(N, false);
    }
    else
    {
        std::fill(point_selected_.begin(), point_selected_.end(), false);
    }

    feats_down_updated_->points.resize(N);

    double maximum_pt_range = 0.0;
    double residual_sum = 0.0;
    int selected_count = 0;

    for (std::size_t i = 0; i < N; i += step)
    {
        const PointType &point_body = feats_downsampled_->points[i];
        double ori_pt_dis = std::sqrt(point_body.x * point_body.x + point_body.y * point_body.y + point_body.z * point_body.z);
        maximum_pt_range = std::max(maximum_pt_range, ori_pt_dis);

        Eigen::Vector3d body(point_body.x, point_body.y, point_body.z);
        Eigen::Vector3d world = state_.rot_end * (body + Lidar_offset_to_IMU) + state_.pos_end;
        PointType point_world;
        point_world.x = static_cast<float>(world.x());
        point_world.y = static_cast<float>(world.y());
        point_world.z = static_cast<float>(world.z());
        point_world.intensity = point_body.intensity;
        point_world.curvature = point_body.curvature;
        feats_down_updated_->points[i] = point_world;

        PointVector &neighbors = nearest_points_[i];
        std::vector<float> neighbor_dists;
        ikd_tree_->Nearest_Search(point_world, kNumMatchPoints, neighbors, neighbor_dists);
        if (neighbors.size() < kNumMatchPoints)
        {
            continue;
        }

        if (!neighbor_dists.empty() && neighbor_dists.back() > static_cast<float>(params_.maximum_pt_kdtree_dis))
        {
            continue;
        }

        Eigen::Vector3f normal;
        float pd = 0.0f;
        if (!FitPlane(neighbors, normal, pd))
        {
            continue;
        }

        bool plane_valid = true;
        for (const auto &pt : neighbors)
        {
            Eigen::Vector3f v(pt.x, pt.y, pt.z);
            float distance = std::fabs(normal.dot(v) + pd);
            if (distance > static_cast<float>(params_.planar_check_threshold))
            {
                if (ori_pt_dis < maximum_pt_range * 0.90 || ori_pt_dis < params_.long_range_point_dis)
                {
                    plane_valid = false;
                    break;
                }
            }
        }

        if (!plane_valid)
        {
            continue;
        }

        float pd2 = normal.dot(Eigen::Vector3f(point_world.x, point_world.y, point_world.z)) + pd;
        double acc_distance = (ori_pt_dis < params_.long_range_point_dis) ? params_.maximum_residual : 1.0;
        if (std::fabs(pd2) >= acc_distance)
        {
            continue;
        }

        point_selected_[i] = true;
        residuals_[i] = std::fabs(pd2);

        PointType coeff;
        coeff.x = normal.x();
        coeff.y = normal.y();
        coeff.z = normal.z();
        coeff.intensity = pd2;

        laser_cloud_ori_->points.push_back(point_body);
        coeff_sel_->points.push_back(coeff);
        residual_sum += std::fabs(pd2);
        ++selected_count;
    }

    laser_cloud_ori_->width = laser_cloud_ori_->points.size();
    laser_cloud_ori_->height = 1;
    laser_cloud_ori_->is_dense = false;

    coeff_sel_->width = coeff_sel_->points.size();
    coeff_sel_->height = 1;
    coeff_sel_->is_dense = false;
    MeasurementSummary summary;
    summary.count = selected_count;
    summary.mean_residual = (selected_count > 0) ? residual_sum / selected_count : std::numeric_limits<double>::infinity();
    return summary;
}

bool LioHandle::FitPlane(const PointVector &neighbors, Eigen::Vector3f &normal, float &pd) const
{
    if (neighbors.size() < kNumMatchPoints)
    {
        return false;
    }

    Eigen::Vector3f centroid = Eigen::Vector3f::Zero();
    for (const auto &pt : neighbors)
    {
        centroid += Eigen::Vector3f(pt.x, pt.y, pt.z);
    }
    centroid /= static_cast<float>(neighbors.size());

    Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
    for (const auto &pt : neighbors)
    {
        Eigen::Vector3f v(pt.x, pt.y, pt.z);
        v -= centroid;
        cov += v * v.transpose();
    }
    cov /= static_cast<float>(neighbors.size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver(cov);
    if (solver.info() != Eigen::Success)
    {
        return false;
    }

    normal = solver.eigenvectors().col(0);
    normal.normalize();
    pd = -normal.dot(centroid);

    if (!normal.allFinite() || !std::isfinite(pd))
    {
        return false;
    }

    if (normal.dot(centroid) < 0.0f)
    {
        normal = -normal;
        pd = -pd;
    }

    return true;
}
