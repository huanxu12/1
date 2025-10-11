#pragma once

#include <vector>

#include <Eigen/Dense>

#include <pybind11/pybind11.h>

#include "python_api/types.hpp"

namespace r3live_python
{

struct Track2D
{
    int id = -1;
    Eigen::Vector2d uv_prev = Eigen::Vector2d::Zero();
    Eigen::Vector2d uv_curr = Eigen::Vector2d::Zero();
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    bool valid = true;
    bool has_world_point = false;
    Eigen::Vector3d pt_world = Eigen::Vector3d::Zero();
};

struct ImageFrameLite
{
    double t = 0.0;                // Timestamp of the current image
};

struct VioMeasurement
{
    std::vector<Track2D> tracks;
    ImageFrameLite image;
};

State29 vio_esikf_step_cpp(const State29 &state, const VioMeasurement &measurement, const VioParams &params);

} // namespace r3live_python
