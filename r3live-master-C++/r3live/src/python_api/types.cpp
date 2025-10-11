#include "python_api/types.hpp"

#include "loam/include/common_lib.h"

State29 StatesGroupToState29(const StatesGroup &state)
{
    State29 out;
    out.rot_end = state.rot_end;
    out.pos_end = state.pos_end;
    out.vel_end = state.vel_end;
    out.bias_g = state.bias_g;
    out.bias_a = state.bias_a;
    out.gravity = state.gravity;
    out.rot_ext_i2c = state.rot_ext_i2c;
    out.pos_ext_i2c = state.pos_ext_i2c;
    out.td_ext_i2c_delta = state.td_ext_i2c_delta;
    out.cam_intrinsic = state.cam_intrinsic;
    out.cov = state.cov;
    out.last_update_time = state.last_update_time;
    out.td_ext_i2c = state.td_ext_i2c;
    return out;
}

void State29ToStatesGroup(const State29 &src, StatesGroup &dst)
{
    dst.rot_end = src.rot_end;
    dst.pos_end = src.pos_end;
    dst.vel_end = src.vel_end;
    dst.bias_g = src.bias_g;
    dst.bias_a = src.bias_a;
    dst.gravity = src.gravity;
    dst.rot_ext_i2c = src.rot_ext_i2c;
    dst.pos_ext_i2c = src.pos_ext_i2c;
    dst.td_ext_i2c_delta = src.td_ext_i2c_delta;
    dst.cam_intrinsic = src.cam_intrinsic;
    dst.cov = src.cov;
    dst.last_update_time = src.last_update_time;
    dst.td_ext_i2c = src.td_ext_i2c;
}

std::vector<Eigen::Vector3d> LidarPointsToEigen(const std::vector<LidarPoint> &pts)
{
    std::vector<Eigen::Vector3d> out;
    out.reserve(pts.size());
    for (const auto &p : pts)
    {
        out.emplace_back(p.x, p.y, p.z);
    }
    return out;
}

