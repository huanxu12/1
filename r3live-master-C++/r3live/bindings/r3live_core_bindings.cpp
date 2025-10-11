#include <memory>

#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "python_api/types.hpp"
#include "python_api/lio_api.hpp"
#include "python_api/vio_api.hpp"
#include "python_api/photometric_api.hpp"
#include "python_api/imu_api.hpp"
#include "python_api/kdtree_api.hpp"
#include "python_api/global_map_api.hpp"
#include "loam/include/so3_math.h"

namespace py = pybind11;

namespace
{

template <typename T>
py::class_<T> bind_pod(py::module &m, const char *name)
{
    return py::class_<T>(m, name).def(py::init<>());
}

} // namespace

PYBIND11_MODULE(r3live_core, m)
{
    m.doc() = "R3LIVE core pybind11 bindings";

    bind_pod<ImuSample>(m, "ImuSample")
        .def(py::init< double, double, double, double, double, double, double >(),
             py::arg("t"), py::arg("ax"), py::arg("ay"), py::arg("az"),
             py::arg("gx"), py::arg("gy"), py::arg("gz"))
        .def_readwrite("t", &ImuSample::t)
        .def_readwrite("ax", &ImuSample::ax)
        .def_readwrite("ay", &ImuSample::ay)
        .def_readwrite("az", &ImuSample::az)
        .def_readwrite("gx", &ImuSample::gx)
        .def_readwrite("gy", &ImuSample::gy)
        .def_readwrite("gz", &ImuSample::gz);

    bind_pod<LidarPoint>(m, "LidarPoint")
        .def(py::init< double, double, double, double, double >(),
             py::arg("x"), py::arg("y"), py::arg("z"),
             py::arg("intensity"), py::arg("curvature"))
        .def_readwrite("x", &LidarPoint::x)
        .def_readwrite("y", &LidarPoint::y)
        .def_readwrite("z", &LidarPoint::z)
        .def_readwrite("intensity", &LidarPoint::intensity)
        .def_readwrite("curvature", &LidarPoint::curvature);

    bind_pod<State29>(m, "State29")
        .def_readwrite("rot_end", &State29::rot_end)
        .def_readwrite("pos_end", &State29::pos_end)
        .def_readwrite("vel_end", &State29::vel_end)
        .def_readwrite("bias_g", &State29::bias_g)
        .def_readwrite("bias_a", &State29::bias_a)
        .def_readwrite("gravity", &State29::gravity)
        .def_readwrite("rot_ext_i2c", &State29::rot_ext_i2c)
        .def_readwrite("pos_ext_i2c", &State29::pos_ext_i2c)
        .def_readwrite("td_ext_i2c_delta", &State29::td_ext_i2c_delta)
        .def_readwrite("cam_intrinsic", &State29::cam_intrinsic)
        .def_readwrite("cov", &State29::cov)
        .def_readwrite("last_update_time", &State29::last_update_time)
        .def_readwrite("td_ext_i2c", &State29::td_ext_i2c);

    bind_pod<LioParams>(m, "LioParams")
        .def_readwrite("lio_update_point_step", &LioParams::lio_update_point_step)
        .def_readwrite("max_iteration", &LioParams::max_iteration)
        .def_readwrite("lidar_time_delay", &LioParams::lidar_time_delay)
        .def_readwrite("filter_size_map", &LioParams::filter_size_map)
        .def_readwrite("fov_degree", &LioParams::fov_degree)
        .def_readwrite("voxel_downsample_size_surf", &LioParams::voxel_downsample_size_surf)
        .def_readwrite("voxel_downsample_size_axis_z", &LioParams::voxel_downsample_size_axis_z)
        .def_readwrite("cube_side_length", &LioParams::cube_side_length)
        .def_readwrite("maximum_pt_kdtree_dis", &LioParams::maximum_pt_kdtree_dis)
        .def_readwrite("maximum_residual", &LioParams::maximum_residual)
        .def_readwrite("planar_check_threshold", &LioParams::planar_check_threshold)
        .def_readwrite("long_range_point_dis", &LioParams::long_range_point_dis)
        .def_readwrite("publish_feature_map", &LioParams::publish_feature_map)
        .def_readwrite("enable_fov_check", &LioParams::enable_fov_check)
        .def_readwrite("enable_downsample", &LioParams::enable_downsample);

    bind_pod<VioParams>(m, "VioParams")
        .def_readwrite("image_width", &VioParams::image_width)
        .def_readwrite("image_height", &VioParams::image_height)
        .def_readwrite("K", &VioParams::K)
        .def_readwrite("dist", &VioParams::dist)
        .def_readwrite("ext_R", &VioParams::ext_R)
        .def_readwrite("ext_t", &VioParams::ext_t)
        .def_readwrite("estimate_i2c_extrinsic", &VioParams::estimate_i2c_extrinsic)
        .def_readwrite("estimate_intrinsic", &VioParams::estimate_intrinsic)
        .def_readwrite("maximum_vio_tracked_pts", &VioParams::maximum_vio_tracked_pts)
        .def_readwrite("image_downsample_ratio", &VioParams::image_downsample_ratio)
        .def_readwrite("cam_measurement_weight", &VioParams::cam_measurement_weight)
        .def_readwrite("esikf_iter_times", &VioParams::esikf_iter_times)
        .def_readwrite("huber_outlier_threshold", &VioParams::huber_outlier_threshold);

    bind_pod<r3live_python::Track2D>(m, "Track2D")
        .def_readwrite("id", &r3live_python::Track2D::id)
        .def_readwrite("uv_prev", &r3live_python::Track2D::uv_prev)
        .def_readwrite("uv_curr", &r3live_python::Track2D::uv_curr)
        .def_readwrite("velocity", &r3live_python::Track2D::velocity)
        .def_readwrite("valid", &r3live_python::Track2D::valid)
        .def_readwrite("has_world_point", &r3live_python::Track2D::has_world_point)
        .def_readwrite("pt_world", &r3live_python::Track2D::pt_world);

    bind_pod<r3live_python::PhotometricTrack>(m, "PhotometricTrack")
        .def_readwrite("id", &r3live_python::PhotometricTrack::id)
        .def_readwrite("valid", &r3live_python::PhotometricTrack::valid)
        .def_readwrite("pt_world", &r3live_python::PhotometricTrack::pt_world)
        .def_readwrite("uv", &r3live_python::PhotometricTrack::uv)
        .def_readwrite("velocity", &r3live_python::PhotometricTrack::velocity)
        .def_readwrite("rgb_map", &r3live_python::PhotometricTrack::rgb_map)
        .def_readwrite("rgb_obs", &r3live_python::PhotometricTrack::rgb_obs)
        .def_readwrite("rgb_obs_dx", &r3live_python::PhotometricTrack::rgb_obs_dx)
        .def_readwrite("rgb_obs_dy", &r3live_python::PhotometricTrack::rgb_obs_dy)
        .def_readwrite("rgb_cov", &r3live_python::PhotometricTrack::rgb_cov);

    bind_pod<r3live_python::PhotometricMeasurement>(m, "PhotometricMeasurement")
        .def_readwrite("image_time", &r3live_python::PhotometricMeasurement::image_time)
        .def_readwrite("tracks", &r3live_python::PhotometricMeasurement::tracks);

    bind_pod<r3live_python::ImageFrameLite>(m, "ImageFrameLite")
        .def_readwrite("t", &r3live_python::ImageFrameLite::t);

    bind_pod<r3live_python::VioMeasurement>(m, "VioMeasurement")
        .def_readwrite("tracks", &r3live_python::VioMeasurement::tracks)
        .def_readwrite("image", &r3live_python::VioMeasurement::image);


    py::class_<ImuProcess, std::unique_ptr<ImuProcess>>(m, "ImuProcess")
        .def(py::init([]() { return python_api::create_imu_process(); }))
        .def("imu_preintegration", [](ImuProcess &proc,
                                       const State29 &state,
                                       const std::vector<ImuSample> &imu_buffer,
                                       double end_pose_dt) {
                return python_api::imu_preintegration(proc, state, imu_buffer, end_pose_dt);
            },
            py::arg("state"), py::arg("imu_buffer"), py::arg("end_pose_dt"))
        .def("process", [](ImuProcess &proc,
                            const State29 &state,
                            double lidar_beg_time,
                            double lidar_end_time,
                            const std::vector<LidarPoint> &points,
                            const std::vector<ImuSample> &imu_buffer) {
                std::vector<LidarPoint> undistorted;
                State29 out_state = python_api::imu_process(proc, state, lidar_beg_time, lidar_end_time, points, imu_buffer, undistorted);
                return py::make_tuple(out_state, undistorted);
            },
            py::arg("state"), py::arg("lidar_beg_time"), py::arg("lidar_end_time"),
            py::arg("points"), py::arg("imu_buffer"))
        .def("lic_point_cloud_undistort", [](ImuProcess &proc,
                                              const State29 &state,
                                              double lidar_beg_time,
                                              double lidar_end_time,
                                              const std::vector<LidarPoint> &points,
                                              const std::vector<ImuSample> &imu_buffer) {
                std::vector<LidarPoint> undistorted;
                python_api::lic_point_cloud_undistort(proc, state, lidar_beg_time, lidar_end_time, points, imu_buffer, undistorted);
                return undistorted;
            },
            py::arg("state"), py::arg("lidar_beg_time"), py::arg("lidar_end_time"),
            py::arg("points"), py::arg("imu_buffer"));

    py::class_<KD_TREE, std::shared_ptr<KD_TREE>>(m, "Kdtree")
        .def(py::init([]() { return python_api::create_kdtree(); }))
        .def("build", [](std::shared_ptr<KD_TREE> tree,
                          const std::vector<LidarPoint> &points,
                          bool set_downsample,
                          double voxel_size) {
                python_api::kdtree_build(tree, points, set_downsample, voxel_size);
            },
            py::arg("points"), py::arg("set_downsample") = false, py::arg("voxel_size") = 0.2)
        .def("add_points", [](std::shared_ptr<KD_TREE> tree,
                               const std::vector<LidarPoint> &points,
                               bool downsample) {
                python_api::kdtree_add_points(tree, points, downsample);
            },
            py::arg("points"), py::arg("downsample") = true)
        .def("nearest", [](std::shared_ptr<KD_TREE> tree,
                             const LidarPoint &query,
                             int k) {
                std::vector<float> distances;
                auto pts = python_api::kdtree_nearest(tree, query, k, distances);
                return py::make_tuple(pts, distances);
            },
            py::arg("query"), py::arg("k") = 5);

    py::class_<LioHandle, std::unique_ptr<LioHandle>>(m, "LioHandle")
        .def(py::init<const LioParams&, const State29&>(), py::arg("params"), py::arg("init_state"))
        .def_property_readonly("params", &LioHandle::params, py::return_value_policy::reference_internal)
        .def_property_readonly("state", &LioHandle::state, py::return_value_policy::reference_internal)
        .def("process_frame", &LioHandle::ProcessFrame, py::arg("frame_pts"), py::arg("imu_since_last"),
             py::arg("frame_begin_time"), py::arg("frame_end_time"), py::call_guard<py::gil_scoped_release>())
        .def("dump_current_map", &LioHandle::DumpCurrentMap, py::call_guard<py::gil_scoped_release>())
        .def("current_state", &LioHandle::CurrentState)
        .def("consume_iteration_states", &LioHandle::ConsumeIterationStates,
             py::call_guard<py::gil_scoped_release>());

    m.def("initialize_lio", &initialize_lio, py::arg("params"), py::arg("init_state"));
    m.def("process_lio_frame", &process_lio_frame, py::arg("handle"), py::arg("frame_pts"),
          py::arg("imu_since_last"), py::arg("frame_begin_time"), py::arg("frame_end_time"),
          py::call_guard<py::gil_scoped_release>());
    m.def("get_current_map", &get_current_map, py::arg("handle"), py::call_guard<py::gil_scoped_release>());

    py::class_<r3live_python::PhotometricHandle>(m, "PhotometricHandle")
        .def(py::init<>())
        .def(py::init<const VioParams &>(), py::arg("params"))
        .def("run", &r3live_python::PhotometricHandle::run,
             py::arg("state"), py::arg("measurement"))
        .def("update_params", &r3live_python::PhotometricHandle::update_params,
             py::arg("params"))
        .def("set_map_colors", &r3live_python::PhotometricHandle::set_map_colors,
             py::arg("ids"), py::arg("colors"))
        .def("get_map_colors", &r3live_python::PhotometricHandle::get_map_colors,
             py::arg("ids"))
        .def("clear_map", &r3live_python::PhotometricHandle::clear_map)
        .def_property_readonly("params", &r3live_python::PhotometricHandle::params,
                               py::return_value_policy::reference_internal);

    py::class_<python_api::GlobalMapHandle>(m, "GlobalMapHandle")
        .def(py::init<int>(), py::arg("start_service") = 0)
        .def("clear", &python_api::GlobalMapHandle::clear)
        .def("size", &python_api::GlobalMapHandle::size)
        .def("load_r3live", &python_api::GlobalMapHandle::load_r3live, py::arg("path"))
        .def("save_r3live", &python_api::GlobalMapHandle::save_r3live, py::arg("path"))
        .def("save_pcd", &python_api::GlobalMapHandle::save_pcd, py::arg("path"), py::arg("min_views") = 3)
        .def("append_points", &python_api::GlobalMapHandle::append_points,
             py::arg("positions"), py::arg("colors"), py::arg("timestamp") = 0.0, py::arg("step") = 1)
        .def("export_arrays",
             [](const python_api::GlobalMapHandle &handle, int min_views) {
                 auto arrays = handle.export_arrays(min_views);
                 const py::ssize_t n = static_cast<py::ssize_t>(arrays.points.size());
                 py::array_t<double> points({n, static_cast<py::ssize_t>(3)});
                 py::array_t<double> colors({n, static_cast<py::ssize_t>(3)});
                 py::array_t<int> views({n});
                 auto points_mut = points.mutable_unchecked<2>();
                 auto colors_mut = colors.mutable_unchecked<2>();
                 auto views_mut = views.mutable_unchecked<1>();
                 for (py::ssize_t i = 0; i < n; ++i)
                 {
                     const auto &p = arrays.points[static_cast<std::size_t>(i)];
                     const auto &c = arrays.colors[static_cast<std::size_t>(i)];
                     points_mut(i, 0) = p.x();
                     points_mut(i, 1) = p.y();
                     points_mut(i, 2) = p.z();
                     colors_mut(i, 0) = c.x();
                     colors_mut(i, 1) = c.y();
                     colors_mut(i, 2) = c.z();
                     views_mut(i) = arrays.views[static_cast<std::size_t>(i)];
                 }
                 return py::make_tuple(points, colors, views);
             },
             py::arg("min_views") = 0);

    m.def("vio_esikf_step_cpp", &r3live_python::vio_esikf_step_cpp,
          py::arg("state"), py::arg("measurement"), py::arg("params"));
    m.def("vio_photometric_step", &r3live_python::vio_photometric_step,
          py::arg("state"), py::arg("measurement"), py::arg("params"));

    m.def("Exp", [](double v1, double v2, double v3) {
        return Exp<double>(v1, v2, v3);
    });
    m.def("SO3Log", [](const Eigen::Matrix3d &R) {
        return SO3_LOG<double>(R);
    });
}
