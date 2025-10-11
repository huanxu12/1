#include "python_api/photometric_api.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "python_api/types.hpp"
#include "loam/include/common_lib.h"
#include "loam/include/so3_math.h"

namespace r3live_python
{

namespace
{

constexpr int kMinimumIterationPts = 10;

inline Eigen::Matrix3d skew(const Eigen::Vector3d &v)
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

inline double get_huber_loss_scale(double residual_norm, double threshold)
{
    threshold = std::max(1e-9, threshold);
    if (residual_norm < 1e-12)
    {
        return 1.0;
    }
    if (residual_norm / threshold < 1.0)
    {
        return 1.0;
    }
    const double sqrt_ratio = std::sqrt(residual_norm / threshold);
    return (2.0 * sqrt_ratio - 1.0) / std::max(residual_norm, 1e-12);
}

inline void apply_intrinsic_lock(StatesGroup &state, const VioParams &params)
{
    Eigen::Matrix<double, 4, 1> cam_intrinsic;
    cam_intrinsic << params.K(0, 0), params.K(1, 1), params.K(0, 2), params.K(1, 2);
    state.cam_intrinsic = cam_intrinsic;
}

inline void apply_extrinsic_lock(StatesGroup &state, const VioParams &params)
{
    state.rot_ext_i2c = params.ext_R;
    state.pos_ext_i2c = params.ext_t;
}

inline Eigen::Matrix3d safe_inverse(const Eigen::Matrix3d &cov)
{
    Eigen::Matrix3d info = Eigen::Matrix3d::Zero();
    for (int i = 0; i < 3; ++i)
    {
        const double v = cov(i, i);
        info(i, i) = (v > 1e-12) ? 1.0 / v : 1.0;
    }
    return info;
}

} // namespace

State29 vio_photometric_step(const State29 &state,
                             const PhotometricMeasurement &measurement,
                             const VioParams &params)
{
    StatesGroup state_iter;
    State29ToStatesGroup(state, state_iter);
    StatesGroup state_anchor = state_iter;

    const bool estimate_extrinsic = params.estimate_i2c_extrinsic != 0;
    const bool estimate_intrinsic = params.estimate_intrinsic != 0;

    if (!estimate_intrinsic)
    {
        apply_intrinsic_lock(state_iter, params);
        apply_intrinsic_lock(state_anchor, params);
    }
    if (!estimate_extrinsic)
    {
        apply_extrinsic_lock(state_iter, params);
        apply_extrinsic_lock(state_anchor, params);
    }

    const int total_tracks = static_cast<int>(measurement.tracks.size());
    if (total_tracks < kMinimumIterationPts)
    {
        State29 out_state = StatesGroupToState29(state_iter);
        out_state.last_update_time = measurement.image_time;
        return out_state;
    }

    constexpr int state_dim = DIM_OF_STATES;
    constexpr int err_size = 3;
    const int rows = total_tracks * err_size;

    Eigen::MatrixXd H_mat = Eigen::MatrixXd::Zero(rows, state_dim);
    Eigen::VectorXd meas_vec = Eigen::VectorXd::Zero(rows);
    Eigen::MatrixXd R_inv = Eigen::MatrixXd::Zero(rows, rows);

    Eigen::Matrix<double, state_dim, state_dim> I_state = Eigen::Matrix<double, state_dim, state_dim>::Identity();

    const double meas_weight = std::max(1e-9, params.cam_measurement_weight);
    Eigen::Matrix<double, state_dim, state_dim> prior_weight = state_anchor.cov * meas_weight;
    Eigen::Matrix<double, state_dim, state_dim> prior_weight_inv = prior_weight.inverse();

    const int max_iters = std::max(1, params.esikf_iter_times);
    const double huber_threshold = std::max(1e-9, params.huber_outlier_threshold);

    double last_repro_err = 3e8;
    double last_avr_repro_err = 0.0;
    bool enough_points = false;
    Eigen::Matrix<double, state_dim, state_dim> KH_mat = Eigen::Matrix<double, state_dim, state_dim>::Zero();

    for (int iter_idx = 0; iter_idx < max_iters; ++iter_idx)
    {
        H_mat.setZero();
        meas_vec.setZero();
        R_inv.setZero();

        const Eigen::Matrix3d R_imu = state_iter.rot_end;
        const Eigen::Vector3d t_imu = state_iter.pos_end;
        const Eigen::Matrix3d R_i2c = state_iter.rot_ext_i2c;
        const Eigen::Vector3d t_i2c = state_iter.pos_ext_i2c;
        const double td_delta = state_iter.td_ext_i2c_delta;

        const Eigen::Matrix3d R_c2w = R_imu * R_i2c;
        const Eigen::Vector3d t_c2w = R_imu * t_i2c + t_imu;
        const Eigen::Matrix3d R_w2c = R_c2w.transpose();
        const Eigen::Vector3d t_w2c = -R_w2c * t_c2w;

        int avail_pt_count = 0;
        double acc_reprojection_error = 0.0;
        int pt_idx = -1;

        for (const auto &track : measurement.tracks)
        {
            if (!track.valid)
            {
                continue;
            }

            const Eigen::Vector3d pt_world = track.pt_world;
            const Eigen::Vector3d pt_cam = R_w2c * pt_world + t_w2c;
            if (pt_cam.z() <= 1e-6)
            {
                continue;
            }

            ++pt_idx;

            const Eigen::Vector2d uv_measure = track.uv;
            Eigen::Vector2d uv_projected;
            uv_projected.x() = state_iter.cam_intrinsic(0) * (pt_cam.x() / pt_cam.z()) + state_iter.cam_intrinsic(2);
            uv_projected.y() = state_iter.cam_intrinsic(1) * (pt_cam.y() / pt_cam.z()) + state_iter.cam_intrinsic(3);
            uv_projected += td_delta * track.velocity;

            const Eigen::Vector3d pt_rgb_map = track.rgb_map;
            const Eigen::Vector3d obs_rgb = track.rgb_obs;
            const Eigen::Vector3d obs_rgb_dx = track.rgb_obs_dx;
            const Eigen::Vector3d obs_rgb_dy = track.rgb_obs_dy;
            const Eigen::Matrix3d rgb_cov = track.rgb_cov;
            const Eigen::Matrix3d rgb_info = safe_inverse(rgb_cov);

            Eigen::Vector3d photometric_err_vec = obs_rgb - pt_rgb_map;
            const double huber_scale = get_huber_loss_scale(photometric_err_vec.norm(), huber_threshold);
            photometric_err_vec *= huber_scale;

            const int row = pt_idx * err_size;
            meas_vec.segment<3>(row) = photometric_err_vec;
            R_inv.block<3, 3>(row, row) = rgb_info * huber_scale * huber_scale;

            Eigen::Matrix<double, 2, 3> mat_pre;
            mat_pre << state_iter.cam_intrinsic(0) / pt_cam.z(), 0.0, -state_iter.cam_intrinsic(0) * pt_cam.x() / pt_cam.z(),
                       0.0, state_iter.cam_intrinsic(1) / pt_cam.z(), -state_iter.cam_intrinsic(1) * pt_cam.y() / pt_cam.z();

            Eigen::Matrix<double, 3, 2> mat_photometric;
            mat_photometric.col(0) = obs_rgb_dx;
            mat_photometric.col(1) = obs_rgb_dy;

            const Eigen::Matrix<double, 3, 3> mat_d_pho_d_img = mat_photometric * mat_pre;

            const Eigen::Vector3d pt_body = R_imu.transpose() * (pt_world - t_imu);
            const Eigen::Matrix3d mat_hat = skew(pt_body);
            const Eigen::Matrix3d mat_A = R_i2c.transpose() * mat_hat;
            const Eigen::Matrix3d mat_B = -R_i2c.transpose() * R_imu.transpose();
            const Eigen::Matrix3d mat_C = skew(pt_cam);
            const Eigen::Matrix3d mat_D = -R_i2c.transpose();

            const double scale = huber_scale;
            H_mat.block<3, 3>(row, 0) = mat_d_pho_d_img * mat_A * scale;
            H_mat.block<3, 3>(row, 3) = mat_d_pho_d_img * mat_B * scale;
            if (estimate_extrinsic)
            {
                H_mat.block<3, 3>(row, 18) = mat_d_pho_d_img * mat_C * scale;
                H_mat.block<3, 3>(row, 21) = mat_d_pho_d_img * mat_D * scale;
            }
            H_mat.block<3, 1>(row, 24) = (mat_photometric * track.velocity.cast<double>()) * scale;
            if (estimate_intrinsic)
            {
                H_mat(row + 0, 25) = (pt_cam.x() / pt_cam.z()) * scale;
                H_mat(row + 1, 26) = (pt_cam.y() / pt_cam.z()) * scale;
                H_mat(row + 0, 27) = scale;
                H_mat(row + 1, 28) = scale;
            }

            acc_reprojection_error += photometric_err_vec.norm();
            ++avail_pt_count;
        }

        if (avail_pt_count < kMinimumIterationPts)
        {
            break;
        }

        enough_points = true;
        const int used_rows = avail_pt_count * err_size;
        Eigen::MatrixXd H_used = H_mat.topRows(used_rows);
        Eigen::VectorXd meas_used = meas_vec.head(used_rows);
        Eigen::MatrixXd R_inv_used = R_inv.topLeftCorner(used_rows, used_rows);

        acc_reprojection_error /= std::max(1, total_tracks);
        last_avr_repro_err = acc_reprojection_error;

        const Eigen::MatrixXd H_t = H_used.transpose();
        const Eigen::MatrixXd Ht_R_inv = H_t * R_inv_used;
        const Eigen::MatrixXd Ht_R_inv_H = Ht_R_inv * H_used;
        const Eigen::MatrixXd temp_inv_mat = (Ht_R_inv_H + prior_weight_inv).inverse();
        KH_mat = temp_inv_mat * Ht_R_inv_H;

        const Eigen::VectorXd neg_meas = -meas_used;
        const Eigen::VectorXd state_delta = state_iter - state_anchor;
        const Eigen::VectorXd solution =
            temp_inv_mat * (Ht_R_inv * neg_meas) - (I_state - KH_mat) * state_delta;

        state_iter = state_iter + solution;

        if (std::fabs(acc_reprojection_error - last_repro_err) < 0.01)
        {
            break;
        }
        last_repro_err = acc_reprojection_error;
    }

    if (!estimate_intrinsic)
    {
        apply_intrinsic_lock(state_iter, params);
    }
    if (!estimate_extrinsic)
    {
        apply_extrinsic_lock(state_iter, params);
    }

    if (enough_points)
    {
        state_iter.cov = (I_state - KH_mat) * state_iter.cov;
    }

    state_iter.td_ext_i2c += state_iter.td_ext_i2c_delta;
    state_iter.td_ext_i2c_delta = 0.0;
    state_iter.last_update_time = measurement.image_time;

    State29 out_state = StatesGroupToState29(state_iter);
    out_state.last_update_time = measurement.image_time;
    return out_state;
}

PhotometricHandle::PhotometricHandle() = default;

PhotometricHandle::PhotometricHandle(const VioParams &params)
    : params_(params)
    , map_colors_()
{
}

void PhotometricHandle::update_params(const VioParams &params)
{
    params_ = params;
}

const VioParams &PhotometricHandle::params() const
{
    return params_;
}

State29 PhotometricHandle::run(const State29 &state,
                               const PhotometricMeasurement &measurement)
{
    PhotometricMeasurement working = measurement;
    if (!map_colors_.empty())
    {
        for (auto &track : working.tracks)
        {
            const auto it = map_colors_.find(track.id);
            if (it != map_colors_.end())
            {
                track.rgb_map = it->second;
            }
        }
    }

    State29 result = vio_photometric_step(state, working, params_);

    for (const auto &track : working.tracks)
    {
        map_colors_[track.id] = track.rgb_map;
    }

    return result;
}

void PhotometricHandle::set_map_colors(const std::vector<int> &ids,
                                       const std::vector<Eigen::Vector3d> &colors)
{
    const std::size_t count = std::min(ids.size(), colors.size());
    for (std::size_t i = 0; i < count; ++i)
    {
        map_colors_[ids[i]] = colors[i];
    }
}

std::vector<Eigen::Vector3d> PhotometricHandle::get_map_colors(const std::vector<int> &ids) const
{
    std::vector<Eigen::Vector3d> out;
    out.reserve(ids.size());
    for (int id : ids)
    {
        const auto it = map_colors_.find(id);
        if (it != map_colors_.end())
        {
            out.push_back(it->second);
        }
        else
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            out.emplace_back(Eigen::Vector3d::Constant(nan));
        }
    }
    return out;
}

void PhotometricHandle::clear_map()
{
    map_colors_.clear();
}

} // namespace r3live_python
