#include "python_api/global_map_api.hpp"

#include <algorithm>
#include <filesystem>
#include <stdexcept>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "tools/tools_serialization.hpp"

namespace python_api
{

namespace
{

constexpr double kDefaultObsCov = 15.0;

} // namespace

GlobalMapHandle::GlobalMapHandle(int if_start_service)
    : map_(if_start_service)
{
}

void GlobalMapHandle::clear()
{
    map_.clear();
}

std::size_t GlobalMapHandle::size() const
{
    return map_.m_rgb_pts_vec.size();
}

void GlobalMapHandle::load_r3live(const std::string &path)
{
    Common_tools::load_obj_from_file(&map_, path, /*if_bin=*/1);
}

void GlobalMapHandle::save_r3live(const std::string &path)
{
    Common_tools::dump_obj_to_file(&map_, path, /*if_bin=*/1);
}

void GlobalMapHandle::save_pcd(const std::string &path, int min_views)
{
    std::filesystem::path out_path(path);
    std::filesystem::path dir = out_path.parent_path();
    std::string filename = out_path.stem().string();
    if (filename.empty())
    {
        throw std::runtime_error("save_pcd requires a valid file path");
    }
    if (dir.empty())
    {
        dir = std::filesystem::current_path();
    }
    map_.save_to_pcd(dir.string(), std::string("/") + filename, min_views);
}

void GlobalMapHandle::append_points(const std::vector<Eigen::Vector3d> &positions,
                                    const std::vector<Eigen::Vector3d> &colors,
                                    double timestamp,
                                    int step)
{
    if (positions.size() != colors.size())
    {
        throw std::invalid_argument("positions and colors must have identical length");
    }
    pcl::PointCloud<pcl::PointXYZRGB> cloud;
    cloud.reserve(positions.size());
    for (std::size_t i = 0; i < positions.size(); ++i)
    {
        pcl::PointXYZRGB pt;
        pt.x = static_cast<float>(positions[i].x());
        pt.y = static_cast<float>(positions[i].y());
        pt.z = static_cast<float>(positions[i].z());
        const Eigen::Vector3d &c = colors[i];
        // RGB_pts stores colors as BGR internally; follow save_to_pcd layout when writing.
        pt.r = static_cast<uint8_t>(std::clamp(c.z(), 0.0, 255.0));
        pt.g = static_cast<uint8_t>(std::clamp(c.y(), 0.0, 255.0));
        pt.b = static_cast<uint8_t>(std::clamp(c.x(), 0.0, 255.0));
        cloud.push_back(pt);
    }

    std::vector<std::shared_ptr<RGB_pts>> affected_pts;
    map_.append_points_to_global_map<pcl::PointXYZRGB>(cloud, timestamp, &affected_pts, std::max(1, step));

    const std::size_t effective = std::min<std::size_t>(affected_pts.size(), colors.size());
    for (std::size_t i = 0; i < effective; ++i)
    {
        if (!affected_pts[i])
        {
            continue;
        }
        vec_3 rgb(colors[i].x(), colors[i].y(), colors[i].z());
        affected_pts[i]->update_rgb(rgb, /*obs_dis=*/1.0, vec_3(kDefaultObsCov, kDefaultObsCov, kDefaultObsCov), timestamp);
    }
}

GlobalMapArrays GlobalMapHandle::export_arrays(int min_views) const
{
    GlobalMapArrays arrays;
    const auto total = map_.m_rgb_pts_vec.size();
    arrays.points.reserve(total);
    arrays.colors.reserve(total);
    arrays.views.reserve(total);
    for (const auto &pt : map_.m_rgb_pts_vec)
    {
        if (!pt)
        {
            continue;
        }
        if (min_views > 0 && pt->m_N_rgb < min_views)
        {
            continue;
        }
        const vec_3 pos = pt->get_pos();
        const vec_3 rgb = pt->get_rgb();
        arrays.points.emplace_back(pos.x(), pos.y(), pos.z());
        arrays.colors.emplace_back(rgb.x(), rgb.y(), rgb.z());
        arrays.views.emplace_back(pt->m_N_rgb);
    }
    return arrays;
}

} // namespace python_api
