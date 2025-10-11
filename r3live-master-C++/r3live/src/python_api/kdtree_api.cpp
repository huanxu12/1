#include "python_api/kdtree_api.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace python_api
{

namespace
{

PointType to_point_type(const LidarPoint &src)
{
    PointType pt;
    pt.x = static_cast<float>(src.x);
    pt.y = static_cast<float>(src.y);
    pt.z = static_cast<float>(src.z);
    pt.intensity = static_cast<float>(src.intensity);
    pt.curvature = static_cast<float>(src.curvature);
    return pt;
}

PointVector to_point_vector(const std::vector<LidarPoint> &points)
{
    PointVector out;
    out.reserve(points.size());
    for (const auto &p : points)
    {
        out.emplace_back(to_point_type(p));
    }
    return out;
}

std::vector<LidarPoint> to_lidar_points(const PointVector &pts)
{
    std::vector<LidarPoint> out;
    out.reserve(pts.size());
    for (const auto &pt : pts)
    {
        LidarPoint dst;
        dst.x = pt.x;
        dst.y = pt.y;
        dst.z = pt.z;
        dst.intensity = pt.intensity;
        dst.curvature = pt.curvature;
        out.push_back(dst);
    }
    return out;
}

} // namespace

std::shared_ptr<KD_TREE> create_kdtree()
{
    return std::make_shared<KD_TREE>();
}

void kdtree_build(std::shared_ptr<KD_TREE> tree,
                  const std::vector<LidarPoint> &points,
                  bool set_downsample_param,
                  double voxel_size)
{
    if (!tree)
    {
        return;
    }
    if (set_downsample_param)
    {
        tree->set_downsample_param(static_cast<float>(voxel_size));
    }
    auto pts = to_point_vector(points);
    tree->Build(std::move(pts));
}

std::vector<LidarPoint> kdtree_nearest(std::shared_ptr<KD_TREE> tree,
                                       const LidarPoint &query,
                                       int k,
                                       std::vector<float> &distances)
{
    std::vector<LidarPoint> out;
    if (!tree)
    {
        distances.clear();
        return out;
    }
    PointVector neighbors;
    tree->Nearest_Search(to_point_type(query), k, neighbors, distances);
    return to_lidar_points(neighbors);
}

void kdtree_add_points(std::shared_ptr<KD_TREE> tree,
                       const std::vector<LidarPoint> &points,
                       bool downsample)
{
    if (!tree)
    {
        return;
    }
    auto pts = to_point_vector(points);
    tree->Add_Points(pts, downsample);
}

} // namespace python_api
