#include "python_api/vio_api.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "loam/include/common_lib.h"
#include "loam/include/so3_math.h"
#include "python_api/types.hpp"

namespace r3live_python
{

namespace
{

constexpr int kMinimumIterationPts = 10;
constexpr double kMinVelocitySquared = 1e-10;

inline Eigen::Matrix3d Skew(const Eigen::Vector3d &v)
{
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

double GetHuberLossScale(double residual_norm, double threshold)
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

void ApplyIntrinsicLock(StatesGroup &state, const VioParams &params)
{
    Eigen::Matrix<double, 4, 1> cam_intrinsic;
    cam_intrinsic << params.K(0, 0), params.K(1, 1), params.K(0, 2), params.K(1, 2);
    state.cam_intrinsic = cam_intrinsic;
}

void ApplyExtrinsicLock(StatesGroup &state, const VioParams &params)
{
    state.rot_ext_i2c = params.ext_R;
    state.pos_ext_i2c = params.ext_t;
}

} // namespace

State29 vio_esikf_step_cpp(const State29 &state, const VioMeasurement &measurement, const VioParams &params)
{
    StatesGroup state_iter;
    State29ToStatesGroup(state, state_iter);
    StatesGroup state_anchor = state_iter;

    const bool estimate_extrinsic = params.estimate_i2c_extrinsic != 0;
    const bool estimate_intrinsic = params.estimate_intrinsic != 0;

    if (!estimate_intrinsic)
    {
        ApplyIntrinsicLock(state_iter, params);
        ApplyIntrinsicLock(state_anchor, params);
    }
    if (!estimate_extrinsic)
    {
        ApplyExtrinsicLock(state_iter, params);
        ApplyExtrinsicLock(state_anchor, params);
    }

    const int total_tracks = static_cast<int>(measurement.tracks.size());
    if (total_tracks < kMinimumIterationPts)
    {
        State29 out_state = StatesGroupToState29(state_iter);
        out_state.last_update_time = measurement.image.t;
        return out_state;
    }

    const int state_dim = DIM_OF_STATES;
    Eigen::MatrixXd H_mat = Eigen::MatrixXd::Zero(total_tracks * 2, state_dim);
    Eigen::VectorXd meas_vec = Eigen::VectorXd::Zero(total_tracks * 2);

    Eigen::Matrix<double, state_dim, state_dim> I_state = Eigen::Matrix<double, state_dim, state_dim>::Identity();
    Eigen::SparseMatrix<double> I_state_spa = I_state.sparseView();

    const double meas_weight = std::max(1e-9, params.cam_measurement_weight);
    Eigen::Matrix<double, state_dim, state_dim> prior_weight = state_anchor.cov * meas_weight;
    Eigen::Matrix<double, state_dim, state_dim> prior_weight_inv = prior_weight.inverse();

    const int max_iters = std::max(1, params.esikf_iter_times);
    const double huber_threshold = std::max(1e-9, params.huber_outlier_threshold);

    std::vector<double> last_reprojection_error_vec(total_tracks, 0.0);
    double last_repro_err = 3e8;
    double last_avr_repro_err = 0.0;
    Eigen::SparseMatrix<double> KH_spa(state_dim, state_dim);
    bool enough_points = false;

    for (int iter_idx = 0; iter_idx < max_iters; ++iter_idx)
    {
        H_mat.setZero();
        meas_vec.setZero();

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

        for (int idx = 0; idx < total_tracks; ++idx)
        {
            const auto &track = measurement.tracks[idx];

            if (!track.valid || !track.has_world_point)
            {
                continue;
            }

            const Eigen::Vector3d pt_world = track.pt_world;
            const Eigen::Vector2d velocity = track.velocity;
            if (velocity.squaredNorm() < kMinVelocitySquared)
            {
                continue;
            }

            const Eigen::Vector3d pt_cam = R_w2c * pt_world + t_w2c;
            if (pt_cam.z() <= 1e-6)
            {
                continue;
            }

            ++pt_idx;
            const int row = pt_idx * 2;

            const Eigen::Vector2d uv_measure = track.uv_curr;
            Eigen::Vector2d uv_projected;
            uv_projected.x() = state_iter.cam_intrinsic(0) * (pt_cam.x() / pt_cam.z()) + state_iter.cam_intrinsic(2);
            uv_projected.y() = state_iter.cam_intrinsic(1) * (pt_cam.y() / pt_cam.z()) + state_iter.cam_intrinsic(3);
            uv_projected += td_delta * velocity;

            const double repro_err = (uv_projected - uv_measure).norm();
            const double huber_scale = GetHuberLossScale(repro_err, huber_threshold);

            acc_reprojection_error += repro_err;
            if (iter_idx == 0 || ((repro_err - last_avr_repro_err * 5.0) < 0.0))
            {
                last_reprojection_error_vec[idx] = repro_err;
            }
            else
            {
                last_reprojection_error_vec[idx] = repro_err;
            }

            Eigen::Matrix<double, 2, 3> mat_pre;
            mat_pre << state_iter.cam_intrinsic(0) / pt_cam.z(), 0.0, -state_iter.cam_intrinsic(0) * pt_cam.x() / pt_cam.z(),
                0.0, state_iter.cam_intrinsic(1) / pt_cam.z(), -state_iter.cam_intrinsic(1) * pt_cam.y() / pt_cam.z();

            const Eigen::Vector3d pt_body = R_imu.transpose() * (pt_world - t_imu);
            const Eigen::Matrix3d mat_A = R_i2c.transpose() * Skew(pt_body);
            const Eigen::Matrix3d mat_B = -R_i2c.transpose() * R_imu.transpose();
            const Eigen::Matrix3d mat_C = Skew(pt_cam);
            const Eigen::Matrix3d mat_D = -R_i2c.transpose();

            const Eigen::Vector2d scaled_residual = (uv_projected - uv_measure) * huber_scale;
            meas_vec.segment<2>(row) = scaled_residual;

            H_mat.block<2, 3>(row, 0) = mat_pre * mat_A * huber_scale;
            H_mat.block<2, 3>(row, 3) = mat_pre * mat_B * huber_scale;
            H_mat.block<2, 1>(row, 24) = velocity * huber_scale;

            if (estimate_extrinsic)
            {
                H_mat.block<2, 3>(row, 18) = mat_pre * mat_C * huber_scale;
                H_mat.block<2, 3>(row, 21) = mat_pre * mat_D * huber_scale;
            }

            if (estimate_intrinsic)
            {
                H_mat(row, 25) = (pt_cam.x() / pt_cam.z()) * huber_scale;
                H_mat(row + 1, 26) = (pt_cam.y() / pt_cam.z()) * huber_scale;
                H_mat(row, 27) = huber_scale;
                H_mat(row + 1, 28) = huber_scale;
            }

            ++avail_pt_count;
        }

        if (avail_pt_count < kMinimumIterationPts)
        {
            break;
        }

        enough_points = true;

        const int used_rows = (pt_idx + 1) * 2;
        Eigen::MatrixXd H_used = H_mat.topRows(used_rows);
        Eigen::VectorXd meas_used = meas_vec.head(used_rows);

        acc_reprojection_error /= std::max(1, total_tracks);
        last_avr_repro_err = acc_reprojection_error;

        Eigen::SparseMatrix<double> H_mat_spa = H_used.sparseView();
        Eigen::SparseMatrix<double> Hsub_T = H_mat_spa.transpose();
        Eigen::SparseMatrix<double> H_T_H_spa = Hsub_T * H_mat_spa;

        Eigen::SparseMatrix<double> prior_inv_spa = prior_weight_inv.sparseView();
        Eigen::SparseMatrix<double> normal_spa = H_T_H_spa + prior_inv_spa;

        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
        solver.compute(normal_spa);

        Eigen::MatrixXd KH_dense;
        Eigen::VectorXd rhs_dense;

        Eigen::VectorXd neg_meas = -meas_used;

        if (solver.info() == Eigen::Success)
        {
            Eigen::MatrixXd Hsub_H_dense = (Hsub_T * H_mat_spa).toDense();
            KH_dense = solver.solve(Hsub_H_dense);
            Eigen::VectorXd rhs_vec = (Hsub_T * neg_meas.sparseView()).toDense();
            rhs_dense = solver.solve(rhs_vec);
        }
        else
        {
            Eigen::MatrixXd normal_dense = normal_spa.toDense();
            Eigen::MatrixXd normal_inv = normal_dense.inverse();
            KH_dense = normal_inv * (Hsub_T * H_mat_spa).toDense();
            Eigen::VectorXd rhs_vec = (Hsub_T * neg_meas.sparseView()).toDense();
            rhs_dense = normal_inv * rhs_vec;
        }

        KH_spa = KH_dense.sparseView();

        Eigen::Matrix<double, DIM_OF_STATES, 1> vec_dense = state_iter - state_anchor;
        Eigen::VectorXd correction_dense = (I_state - KH_dense) * vec_dense;
        Eigen::VectorXd solution = rhs_dense - correction_dense;

        state_iter = state_iter + solution;

        if (std::fabs(acc_reprojection_error - last_repro_err) < 0.01)
        {
            break;
        }
        last_repro_err = acc_reprojection_error;
    }

    if (!estimate_intrinsic)
    {
        ApplyIntrinsicLock(state_iter, params);
    }
    if (!estimate_extrinsic)
    {
        ApplyExtrinsicLock(state_iter, params);
    }

    if (enough_points && KH_spa.nonZeros() > 0)
    {
        state_iter.cov = ((I_state_spa - KH_spa) * state_iter.cov.sparseView()).toDense();
    }

    state_iter.td_ext_i2c += state_iter.td_ext_i2c_delta;
    state_iter.td_ext_i2c_delta = 0.0;
    state_iter.last_update_time = measurement.image.t;

    State29 out_state = StatesGroupToState29(state_iter);
    out_state.last_update_time = measurement.image.t;
    return out_state;
}

} // namespace r3live_python
