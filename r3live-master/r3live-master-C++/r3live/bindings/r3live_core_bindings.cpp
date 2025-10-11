#include <memory>

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "python_api/types.hpp"
#include "python_api/lio_api.hpp"
#include "python_api/vio_api.hpp"

namespace py = pybind11;

namespace
{
LioParams dict_to_lio_params(const py::dict &d)
{
    LioParams params;
    if (d.contains("lio_update_point_step"))
        params.lio_update_point_step = d["lio_update_point_step"].cast<int>();
    if (d.contains("max_iteration"))
        params.max_iteration = d["max_iteration"].cast<int>();
    if (d.contains("lidar_time_delay"))
        params.lidar_time_delay = d["lidar_time_delay"].cast<double>();
    if (d.contains("filter_size_map"))
        params.filter_size_map = d["filter_size_map"].cast<double>();
    if (d.contains("fov_degree"))
        params.fov_degree = d["fov_degree"].cast<double>();
    if (d.contains("voxel_downsample_size_surf"))
        params.voxel_downsample_size_surf = d["voxel_downsample_size_surf"].cast<double>();
    if (d.contains("voxel_downsample_size_axis_z"))
        params.voxel_downsample_size_axis_z = d["voxel_downsample_size_axis_z"].cast<double>();
    if (d.contains("cube_side_length"))
        params.cube_side_length = d["cube_side_length"].cast<double>();
    if (d.contains("maximum_pt_kdtree_dis"))
        params.maximum_pt_kdtree_dis = d["maximum_pt_kdtree_dis"].cast<double>();
    if (d.contains("maximum_residual"))
        params.maximum_residual = d["maximum_residual"].cast<double>();
    if (d.contains("planar_check_threshold"))
        params.planar_check_threshold = d["planar_check_threshold"].cast<double>();
    if (d.contains("long_range_point_dis"))
        params.long_range_point_dis = d["long_range_point_dis"].cast<double>();
    if (d.contains("publish_feature_map"))
        params.publish_feature_map = d["publish_feature_map"].cast<bool>();
    if (d.contains("enable_fov_check"))
        params.enable_fov_check = d["enable_fov_check"].cast<bool>();
    if (d.contains("enable_downsample"))
        params.enable_downsample = d["enable_downsample"].cast<bool>();
    return params;
}

State29 dict_to_state(const py::dict &d)
{
    State29 s;
    if (d.contains("rot_end"))
        s.rot_end = d["rot_end"].cast<Eigen::Matrix3d>();
    if (d.contains("pos_end"))
        s.pos_end = d["pos_end"].cast<Eigen::Vector3d>();
    if (d.contains("vel_end"))
        s.vel_end = d["vel_end"].cast<Eigen::Vector3d>();
    if (d.contains("bias_g"))
        s.bias_g = d["bias_g"].cast<Eigen::Vector3d>();
    if (d.contains("bias_a"))
        s.bias_a = d["bias_a"].cast<Eigen::Vector3d>();
    if (d.contains("gravity"))
        s.gravity = d["gravity"].cast<Eigen::Vector3d>();
    if (d.contains("rot_ext_i2c"))
        s.rot_ext_i2c = d["rot_ext_i2c"].cast<Eigen::Matrix3d>();
    if (d.contains("pos_ext_i2c"))
        s.pos_ext_i2c = d["pos_ext_i2c"].cast<Eigen::Vector3d>();
    if (d.contains("td_ext_i2c_delta"))
        s.td_ext_i2c_delta = d["td_ext_i2c_delta"].cast<double>();
    if (d.contains("cam_intrinsic"))
        s.cam_intrinsic = d["cam_intrinsic"].cast<Eigen::Matrix<double, 4, 1>>();
    if (d.contains("cov"))
        s.cov = d["cov"].cast<Eigen::Matrix<double, 29, 29>>();
    if (d.contains("last_update_time"))
        s.last_update_time = d["last_update_time"].cast<double>();
    if (d.contains("td_ext_i2c"))
        s.td_ext_i2c = d["td_ext_i2c"].cast<double>();
    return s;
}

py::dict state_to_dict(const State29 &s)
{
    py::dict d;
    d["rot_end"] = py::cast(s.rot_end);
    d["pos_end"] = py::cast(s.pos_end);
    d["vel_end"] = py::cast(s.vel_end);
    d["bias_g"] = py::cast(s.bias_g);
    d["bias_a"] = py::cast(s.bias_a);
    d["gravity"] = py::cast(s.gravity);
    d["rot_ext_i2c"] = py::cast(s.rot_ext_i2c);
    d["pos_ext_i2c"] = py::cast(s.pos_ext_i2c);
    d["td_ext_i2c_delta"] = s.td_ext_i2c_delta;
    d["cam_intrinsic"] = py::cast(s.cam_intrinsic);
    d["cov"] = py::cast(s.cov);
    d["last_update_time"] = s.last_update_time;
    d["td_ext_i2c"] = s.td_ext_i2c;
    return d;
}

LidarPoint dict_to_lidar_point(const py::dict &d)
{
    LidarPoint pt;
    pt.x = d["x"].cast<double>();
    pt.y = d["y"].cast<double>();
    pt.z = d["z"].cast<double>();
    pt.intensity = d.contains("intensity") ? d["intensity"].cast<double>() : 0.0;
    pt.curvature = d.contains("curvature") ? d["curvature"].cast<double>() : 0.0;
    return pt;
}

ImuSample dict_to_imu_sample(const py::dict &d)
{
    ImuSample imu;
    imu.t = d["t"].cast<double>();
    imu.ax = d["ax"].cast<double>();
    imu.ay = d["ay"].cast<double>();
    imu.az = d["az"].cast<double>();
    imu.gx = d["gx"].cast<double>();
    imu.gy = d["gy"].cast<double>();
    imu.gz = d["gz"].cast<double>();
    return imu;
}

py::dict lidar_point_to_dict(const LidarPoint &pt)
{
    py::dict d;
    d["x"] = pt.x;
    d["y"] = pt.y;
    d["z"] = pt.z;
    d["intensity"] = pt.intensity;
    d["curvature"] = pt.curvature;
    return d;
}

std::vector<LidarPoint> list_to_lidar_points(const py::list &lst)
{
    std::vector<LidarPoint> pts;
    pts.reserve(lst.size());
    for (const auto &item : lst)
    {
        pts.emplace_back(dict_to_lidar_point(item.cast<py::dict>()));
    }
    return pts;
}

std::vector<ImuSample> list_to_imu_samples(const py::list &lst)
{
    std::vector<ImuSample> samples;
    samples.reserve(lst.size());
    for (const auto &item : lst)
    {
        samples.emplace_back(dict_to_imu_sample(item.cast<py::dict>()));
    }
    return samples;
}

py::capsule make_lio_capsule(const py::dict &params_dict, const py::dict &state_dict)
{
    auto handle = initialize_lio(dict_to_lio_params(params_dict), dict_to_state(state_dict));
    auto *raw = handle.release();
    return py::capsule(raw, "LioHandle", [](PyObject *capsule) {
        auto *ptr = static_cast<LioHandle *>(py::capsule(capsule).get_pointer());
        delete ptr;
    });
}

LioHandle &get_lio_handle(py::capsule capsule)
{
    auto *ptr = static_cast<LioHandle *>(capsule.get_pointer());
    if (!ptr)
    {
        throw std::runtime_error("Invalid LioHandle capsule");
    }
    return *ptr;
}

State29 process_lio(py::capsule capsule,
                    const py::list &frame_pts,
                    const py::list &imu_seq,
                    double t_begin,
                    double t_end)
{
    auto pts = list_to_lidar_points(frame_pts);
    auto imu = list_to_imu_samples(imu_seq);
    auto state = process_lio_frame(get_lio_handle(capsule), pts, imu, t_begin, t_end);
    return state;
}

py::list fetch_map(py::capsule capsule)
{
    py::list lst;
    for (const auto &pt : get_current_map(get_lio_handle(capsule)))
    {
        lst.append(lidar_point_to_dict(pt));
    }
    return lst;
}

} // namespace

PYBIND11_MODULE(r3live_core, m)
{
    m.doc() = "R3LIVE core pybind11 bindings";

    m.def("initialize_lio", &make_lio_capsule, py::arg("params"), py::arg("init_state"));
    m.def("process_lio_frame",
          [](py::capsule capsule, const py::list &frame_pts, const py::list &imu_seq,
             double frame_begin_time, double frame_end_time) {
              auto state = process_lio(capsule, frame_pts, imu_seq, frame_begin_time, frame_end_time);
              return state_to_dict(state);
          },
          py::arg("handle"), py::arg("frame_pts"), py::arg("imu_since_last"),
          py::arg("frame_begin_time"), py::arg("frame_end_time"));
    m.def("get_current_map", &fetch_map, py::arg("handle"));

    m.def("vio_esikf_step_cpp",
          [](const py::dict &state_dict, const py::object &measurement, const py::dict &params_dict) {
              State29 state = dict_to_state(state_dict);
              auto params = params_dict.cast<r3live_python::VioParams>();
              auto result = r3live_python::vio_esikf_step_cpp(state, measurement, params);
              return state_to_dict(result);
          },
          py::arg("state"), py::arg("measurement"), py::arg("params"));
}

