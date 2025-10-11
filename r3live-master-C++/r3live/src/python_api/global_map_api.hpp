#pragma once

#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include <Eigen/Core>

#include "rgb_map/pointcloud_rgbd.hpp"

namespace python_api
{

struct GlobalMapArrays
{
    std::vector<Eigen::Vector3d> points;
    std::vector<Eigen::Vector3d> colors;
    std::vector<int> views;
};

class GlobalMapHandle
{
  public:
    explicit GlobalMapHandle(int if_start_service = 0);

    void clear();
    std::size_t size() const;

    void load_r3live(const std::string &path);
    void save_r3live(const std::string &path);

    void save_pcd(const std::string &path, int min_views);

    void append_points(const std::vector<Eigen::Vector3d> &positions,
                       const std::vector<Eigen::Vector3d> &colors,
                       double timestamp,
                       int step = 1);

    GlobalMapArrays export_arrays(int min_views = 0) const;

  private:
    Global_map map_;
};

} // namespace python_api
