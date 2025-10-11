// 仅为绑定入口骨架示例（不参与编译），请在 C++ 仓库内按需实现
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/eigen.h>
#include "../types.hpp"
#include "../lio_api.hpp"
#include "../vio_api.hpp"

namespace py = pybind11;

PYBIND11_MODULE(r3live_core, m) {
  m.doc() = "R3LIVE core operators (pybind11)";

  // 绑定 POD 类型（示例）
  py::class_<ImuSample>(m, "ImuSample")
    .def(py::init<>())
    .def_readwrite("t", &ImuSample::t)
    .def_readwrite("ax", &ImuSample::ax)
    .def_readwrite("ay", &ImuSample::ay)
    .def_readwrite("az", &ImuSample::az)
    .def_readwrite("gx", &ImuSample::gx)
    .def_readwrite("gy", &ImuSample::gy)
    .def_readwrite("gz", &ImuSample::gz);

  py::class_<LidarPoint>(m, "LidarPoint")
    .def(py::init<>())
    .def_readwrite("x", &LidarPoint::x)
    .def_readwrite("y", &LidarPoint::y)
    .def_readwrite("z", &LidarPoint::z)
    .def_readwrite("intensity", &LidarPoint::intensity)
    .def_readwrite("curvature", &LidarPoint::curvature);

  // 省略 State29/LioParams/VioParams 的详细字段绑定示例

  // LIO 句柄与 API
  py::class_<LioHandle>(m, "LioHandle"); // 句柄前置声明即可
  m.def("initialize_lio", &initialize_lio);
  m.def("process_lio_frame", &process_lio_frame);
  m.def("get_current_map", &get_current_map);

  // VIO 重投影 ESIKF
  m.def("vio_esikf_step_cpp", &vio_esikf_step_cpp);
}

