#pragma once

#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "python_api/types.hpp"

namespace r3live_python
{

struct PhotometricTrack
{
    int id = -1;
    bool valid = true;
    Eigen::Vector3d pt_world = Eigen::Vector3d::Zero();
    Eigen::Vector2d uv = Eigen::Vector2d::Zero();
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    Eigen::Vector3d rgb_map = Eigen::Vector3d::Zero();
    Eigen::Vector3d rgb_obs = Eigen::Vector3d::Zero();
    Eigen::Vector3d rgb_obs_dx = Eigen::Vector3d::Zero();
    Eigen::Vector3d rgb_obs_dy = Eigen::Vector3d::Zero();
    Eigen::Matrix3d rgb_cov = Eigen::Matrix3d::Identity();
};

struct PhotometricMeasurement
{
    double image_time = 0.0;
    std::vector<PhotometricTrack> tracks;
};

State29 vio_photometric_step(const State29 &state,
                             const PhotometricMeasurement &measurement,
                             const VioParams &params);

class PhotometricHandle
{
  public:
    PhotometricHandle();
    explicit PhotometricHandle(const VioParams &params);

    void update_params(const VioParams &params);
    const VioParams &params() const;

    State29 run(const State29 &state,
                const PhotometricMeasurement &measurement);

    void set_map_colors(const std::vector<int> &ids,
                        const std::vector<Eigen::Vector3d> &colors);
    std::vector<Eigen::Vector3d> get_map_colors(const std::vector<int> &ids) const;
    void clear_map();

  private:
    VioParams params_;
    std::unordered_map<int, Eigen::Vector3d> map_colors_;
};

} // namespace r3live_python
