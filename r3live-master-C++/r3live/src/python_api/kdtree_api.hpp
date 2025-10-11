#pragma once

#include <memory>
#include <vector>

#include "loam/include/kd_tree/ikd_Tree.h"
#include "python_api/types.hpp"

namespace python_api
{

std::shared_ptr<KD_TREE> create_kdtree();

void kdtree_build(std::shared_ptr<KD_TREE> tree,
                  const std::vector<LidarPoint> &points,
                  bool set_downsample_param,
                  double voxel_size);

std::vector<LidarPoint> kdtree_nearest(std::shared_ptr<KD_TREE> tree,
                                       const LidarPoint &query,
                                       int k,
                                       std::vector<float> &distances);

void kdtree_add_points(std::shared_ptr<KD_TREE> tree,
                       const std::vector<LidarPoint> &points,
                       bool downsample);

} // namespace python_api
